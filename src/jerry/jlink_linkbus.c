/* jlink_linkbus.c -- JagLink over the frontend-hosted link bus.
 *
 * WHAT CROSSES.  JagLink is a bare wire between two JERRY UARTs (BattleSphere,
 * AirCars, Doom), so a message is one character.  It is posted the moment it
 * starts shifting out of the sender and stamped at its STOP BIT, one character
 * time later, and it lands straight in the receiver's RBF at that tick.  That
 * is the wire exactly: on hardware the receiver's shift register fills while
 * the sender's empties, so the partner holds the byte the instant the sender
 * is done with it.  The byte-stream transports cannot do this -- they only
 * learn of a byte once it has gone -- and pay a second character time on the
 * far side for it, which BattleSphere does not survive over this bus: its ring
 * protocol reports "Unable to locate any other players" as a match starts.
 * Several consoles on one bus hear every byte, as a CatBox hub does.
 *
 * WHEN.  Each console publishes a horizon ahead of itself and asks for exactly
 * that much: the coordinator grants only up to what every peer has promised
 * to be quiet before, so the machines step in horizon-sized lockstep.  A stop
 * bit is always a character away, so the horizon is kept inside one character
 * (3/4 of it) and a stamp is a promise already kept; it is clamped anyway to
 * the highest horizon ever published, which is what makes a baud change
 * mid-session safe.
 *
 * Messages are drained from the bus ONLY right after advance() returns.  At
 * that moment every byte stamped at or before the grant is already in the
 * inbox (a peer publishes a horizon only after posting everything stamped
 * before it), so which bytes land at which slice is a function of emulated
 * time alone, never of which thread got there first.  A byte lands at the
 * first slice boundary at or after its tick -- within one halfline.
 *
 * WHAT DOES NOT.  The pending queue and the link clock are not in savestates:
 * the clock only has to move forward, and a state loaded mid-byte loses at
 * most the bytes in flight, which JagLink games already retry.
 */
#include <stdlib.h>
#include <string.h>
#include "jlink.h"
#include "jlink_linkbus.h"
#include "uart.h"

/* Link ticks per second: nanoseconds of emulated time. */
#define JLINK_LB_CLOCK        1000000000ull
#define JLINK_LB_HORIZON_MAX  500000ull   /* before a game sets a baud */
#define JLINK_LB_HORIZON_MIN  20000ull
#define JLINK_LB_PENDING      1024

typedef struct
{
   uint64_t tick;
   uint8_t  byte;
} JLinkLBPending;

int jlinkLBAttached = 0;

static const struct retro_link_interface *lbLink = NULL;
static retro_link_port_t *lbHandle = NULL;
static int lbCabled = 0;
static double lbNowUs = 0.0;
static uint64_t lbFloor = 0;
static uint64_t lbGrant = 0;
static uint64_t lbNextCheck = 0;
static uint64_t lbPublished = 0;   /* highest safe tick ever published */
static uint64_t lbHorizonCap = 0;  /* VJ_LINKBUS_HORIZON_NS, 0 = none */

static JLinkLBPending lbPending[JLINK_LB_PENDING];
static unsigned lbPendHead = 0;
static unsigned lbPendCount = 0;

static uint64_t JLinkLBNow(void)
{
   uint64_t t = (uint64_t)(lbNowUs * 1000.0);
   /* Never backwards, even across a rounding step. */
   if (t < lbFloor)
      t = lbFloor;
   lbFloor = t;
   return t;
}

/* Three quarters of a character at the divider the game has set -- emulated
 * state, so every peer replaying the same inputs picks the same one. */
static uint64_t JLinkLBHorizon(void)
{
   uint64_t h = (uint64_t)(UARTCharUsec() * 750.0);
   if (h > JLINK_LB_HORIZON_MAX)
      h = JLINK_LB_HORIZON_MAX;
   if (lbHorizonCap && h > lbHorizonCap)
      h = lbHorizonCap;
   if (h < JLINK_LB_HORIZON_MIN)
      h = JLINK_LB_HORIZON_MIN;
   return h;
}

void JLinkLBSetInterface(const struct retro_link_interface *link)
{
   lbLink = link;
}

int JLinkLBAvailable(void)
{
   return lbLink != NULL;
}

static void JLinkLBRefreshPeers(void)
{
   unsigned count = 0;
   int self;
   if (!lbHandle)
   {
      lbCabled = 0;
      return;
   }
   self = lbLink->peers(lbHandle, &count);
   lbCabled = (self >= 0 && count >= 2);
}

int JLinkLBAttach(void)
{
   const char *cap;
   if (!lbLink)
      return 0;
   if (lbHandle)
      return 1;
   /* A diagnostic knob: the horizon never changes what lands when, only how
    * often the machines meet, so capping it is a pure cost experiment. */
   cap = getenv("VJ_LINKBUS_HORIZON_NS");
   lbHorizonCap = (cap && atoi(cap) > 0) ? (uint64_t)atoi(cap) : 0;
   lbHandle = lbLink->attach(0, JLINK_LB_PROTOCOL, JLINK_LB_CLOCK);
   if (!lbHandle)
      return 0;
   jlinkLBAttached = 1;
   lbPendHead = 0;
   lbPendCount = 0;
   lbGrant = 0;
   lbNextCheck = 0;
   JLinkLBRefreshPeers();
   return 1;
}

void JLinkLBDetach(void)
{
   if (lbHandle && lbLink)
      lbLink->detach(lbHandle);
   lbHandle = NULL;
   jlinkLBAttached = 0;
   lbCabled = 0;
   lbPendHead = 0;
   lbPendCount = 0;
}

int JLinkLBCabled(void)
{
   return lbHandle != NULL && lbCabled;
}

void JLinkLBSendAt(uint8_t b, double usecAhead)
{
   uint64_t tick;
   if (!lbHandle || !lbCabled)
      return;
   tick = JLinkLBNow() + (uint64_t)(usecAhead * 1000.0);
   if (tick < lbPublished)
      tick = lbPublished;
   lbLink->send(lbHandle, tick, RETRO_LINK_BROADCAST, &b, 1);
}

static void JLinkLBDrain(void)
{
   uint8_t buf[64];
   uint64_t tick;
   unsigned from;
   size_t len = sizeof(buf);
   while (lbLink->recv(lbHandle, &tick, &from, buf, &len))
   {
      size_t i;
      for (i = 0; i < len && lbPendCount < JLINK_LB_PENDING; i++)
      {
         unsigned tail = (lbPendHead + lbPendCount) % JLINK_LB_PENDING;
         lbPending[tail].tick = tick;
         lbPending[tail].byte = buf[i];
         lbPendCount++;
      }
      len = sizeof(buf);
   }
}

static void JLinkLBRelease(uint64_t now)
{
   while (lbPendCount > 0 && lbPending[lbPendHead].tick <= now)
   {
      UARTRxLand(lbPending[lbPendHead].byte);
      lbPendHead = (lbPendHead + 1) % JLINK_LB_PENDING;
      lbPendCount--;
   }
}

void JLinkLBSlice(double usec)
{
   uint64_t now;
   uint64_t safe;
   uint32_t wake;
   uint64_t grant;

   lbNowUs += usec;
   now = JLinkLBNow();

   if (lbGrant == RETRO_LINK_UNBOUNDED ? now < lbNextCheck : now < lbGrant)
   {
      JLinkLBRelease(now);
      return;
   }

   for (;;)
   {
      safe = now + JLinkLBHorizon();
      if (safe < lbPublished)
         safe = lbPublished;
      lbPublished = safe;
      wake = RETRO_LINK_WAKE_NONE;
      grant = lbLink->advance(lbHandle, now, safe, safe, &wake);
      JLinkLBDrain();
      if (wake & (RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED))
         JLinkLBRefreshPeers();
      if (grant == RETRO_LINK_UNBOUNDED)
      {
         lbGrant = RETRO_LINK_UNBOUNDED;
         lbNextCheck = safe;
         JLinkLBRefreshPeers();
         break;
      }
      if (grant > now)
      {
         lbGrant = grant;
         break;
      }
      /* Woken early (a message or a cable change) with no time granted:
       * take it in and ask again. */
   }
   JLinkLBRelease(now);
}
