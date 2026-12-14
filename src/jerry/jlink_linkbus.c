/* jlink_linkbus.c -- JagLink over the frontend-hosted link bus
 * (RETRO_ENVIRONMENT_GET_LINK_INTERFACE, link interface v1).
 *
 * WHAT CROSSES.  JagLink is a bare wire between two JERRY UARTs (BattleSphere,
 * AirCars, Doom), so a message is one character.  It is posted the moment it
 * starts shifting out of the sender and stamped at its STOP BIT, one character
 * time later, and it lands straight in the receiver's RBF at that tick.  That
 * is the wire exactly: the receiver's shift register fills while the sender's
 * empties, so the partner holds the byte the instant the sender is done with
 * it.  Several consoles on one bus hear every byte, as a CatBox hub does.
 *
 * THE CLOCK.  A port tick is a nanosecond of emulated time (jag-uart,
 * 1000000000 Hz).  Emulated time here is the count of RISC cycles the slices
 * have run, an integer; the tick is floor(cycles * 1e9 / rate), exact in
 * integers, so it never rounds backwards and never drifts.
 *
 * THE SPAN.  While the port is attached every retro_run covers a fixed span
 * of ticks: 16651556 ns NTSC (a 524-halfline field, 16651555.6 ns, rounded),
 * 19968000 ns PAL (a 624-halfline field exactly).  retro_run starts with the
 * frame-start advance, bounds every slice by the grant, the frame end and the
 * next landing before it runs it, and ends with the frame-end publish.
 *
 * DELIVERY.  A byte is received once the grant passes its landing tick, which
 * is always before this console reaches it (no slice crosses the grant), and
 * the slice that reaches the tick lands it in RBF.  The queue, the clock and
 * the promise are in the savestate (JLinkLBStateSave).
 */
#include <stdlib.h>
#include <string.h>
#include "jlink.h"
#include "jlink_linkbus.h"
#include "uart.h"
#include "state.h"

#define JLINK_LB_CLOCK        1000000000ull
#define JLINK_LB_HORIZON_MAX  500000ull   /* before a game sets a baud */
#define JLINK_LB_HORIZON_MIN  20000ull
#define JLINK_LB_PENDING      1024
#define JLINK_LB_STATE_MAGIC  0x4A4C4231u /* "JLB1" */

typedef struct
{
   uint64_t tick;
   uint8_t  byte;
} JLinkLBPending;

int jlinkLBAttached = 0;

static const struct retro_link_interface *lbLink = NULL;
static retro_link_port_t *lbHandle = NULL;
static int lbCabled = 0;

/* Timing the clock latches at its first retro_run (JLinkLBSetTiming). */
static uint64_t lbWantRate = 26590906ull;
static uint64_t lbWantSpan = 16651556ull;
static uint64_t lbRate = 0;         /* RISC cycles a second, 0 = not latched */
static uint64_t lbSpan = 0;         /* ticks a retro_run */

static uint64_t lbCycles = 0;       /* RISC cycles run while linked */
static uint64_t lbEdge = 0;         /* tick at the frame edge */
static uint64_t lbFrameEnd = 0;     /* this retro_run's frame-end tick */
static uint64_t lbSafe = 0;         /* highest promise published */
static uint64_t lbGrant = 0;        /* latest grant, or RETRO_LINK_UNBOUNDED */
static uint64_t lbLocal = 0;        /* local tick of the latest advance */
static int lbInRun = 0;

static JLinkLBPending lbPending[JLINK_LB_PENDING];
static unsigned lbPendHead = 0;
static unsigned lbPendCount = 0;

static uint64_t lb_ns(uint64_t cycles)
{
   return (cycles / lbRate) * JLINK_LB_CLOCK
        + ((cycles % lbRate) * JLINK_LB_CLOCK) / lbRate;
}

/* The fewest cycles whose tick is at least t. */
static uint64_t lb_cycles_for(uint64_t t)
{
   uint64_t r = t % JLINK_LB_CLOCK;
   return (t / JLINK_LB_CLOCK) * lbRate
        + (r * lbRate + JLINK_LB_CLOCK - 1) / JLINK_LB_CLOCK;
}

/* Three quarters of a character at the divider the game has set. */
static uint64_t JLinkLBHorizon(void)
{
   uint64_t h = (uint64_t)(UARTCharUsec() * 750.0);
   if (h > JLINK_LB_HORIZON_MAX)
      h = JLINK_LB_HORIZON_MAX;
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

void JLinkLBSetTiming(uint64_t risc_rate, uint64_t span_ns)
{
   lbWantRate = risc_rate;
   lbWantSpan = span_ns;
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
   if (!lbLink)
      return 0;
   if (lbHandle)
      return 1;
   lbHandle = lbLink->attach(0, JLINK_LB_PROTOCOL, JLINK_LB_CLOCK);
   if (!lbHandle)
      return 0;
   jlinkLBAttached = 1;
   /* A new numbering: the clock starts at 0 in the next retro_run. */
   lbRate = 0;
   lbCycles = 0;
   lbEdge = 0;
   lbSafe = 0;
   lbLocal = 0;
   lbGrant = RETRO_LINK_UNBOUNDED;
   lbPendHead = 0;
   lbPendCount = 0;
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
   lbInRun = 0;
   lbPendHead = 0;
   lbPendCount = 0;
}

int JLinkLBCabled(void)
{
   return lbHandle != NULL && lbCabled;
}

int JLinkLBActive(void)
{
   return lbHandle != NULL;
}

void JLinkLBSendAt(uint8_t b, double usecAhead)
{
   uint64_t tick;
   if (!lbHandle || !lbCabled || !lbInRun)
      return;
   tick = lb_ns(lbCycles) + (uint64_t)(usecAhead * 1000.0 + 0.5);
   if (tick < lbSafe)
      tick = lbSafe;
   lbLink->send_msg(lbHandle, tick, RETRO_LINK_BROADCAST, &b, 1);
}

static void JLinkLBDrain(void)
{
   uint8_t buf[64];
   uint64_t tick;
   unsigned from;
   size_t len;
   for (;;)
   {
      len = sizeof(buf);
      if (!lbLink->recv_msg(lbHandle, &tick, &from, buf, &len))
      {
         if (len == 0)
            break;
         /* Longer than any message of ours: take it off and drop it. */
         lbLink->recv_msg(lbHandle, NULL, NULL, NULL, NULL);
         continue;
      }
      if (len == 1 && lbPendCount < JLINK_LB_PENDING)
      {
         unsigned tail = (lbPendHead + lbPendCount) % JLINK_LB_PENDING;
         lbPending[tail].tick = tick;
         lbPending[tail].byte = buf[0];
         lbPendCount++;
      }
   }
}

/* Lands every byte whose tick this console has reached. */
static void JLinkLBRelease(uint64_t now)
{
   while (lbPendCount > 0 && lbPending[lbPendHead].tick <= now)
   {
      UARTRxLand(lbPending[lbPendHead].byte);
      lbPendHead = (lbPendHead + 1) % JLINK_LB_PENDING;
      lbPendCount--;
   }
}

static void JLinkLBAdvance(uint64_t local, uint64_t request)
{
   uint32_t wake = RETRO_LINK_WAKE_MESSAGE;
   uint64_t safe = local + JLinkLBHorizon();
   if (safe < lbSafe)
      safe = lbSafe;
   lbSafe = safe;
   if (request > safe)
      request = safe;
   if (request > lbFrameEnd)
      request = lbFrameEnd;
   if (request < local)
      request = local;
   lbLocal = local;
   lbGrant = lbLink->advance(lbHandle, local, safe, request, &wake);
   if (wake & (RETRO_LINK_WAKE_TOPOLOGY | RETRO_LINK_WAKE_DETACHED))
      JLinkLBRefreshPeers();
   JLinkLBDrain();
}

void JLinkLBRunBegin(void)
{
   if (!lbHandle)
      return;
   if (!lbRate)
   {
      lbRate = lbWantRate;
      lbSpan = lbWantSpan;
      lbCycles = 0;
      lbEdge = 0;
   }
   lbInRun = 1;
   lbFrameEnd = lbEdge + lbSpan;
   /* Frame start: where the port stands, before anything runs. */
   JLinkLBAdvance(lbEdge, lbFrameEnd);
   JLinkLBRelease(lb_ns(lbCycles));
}

uint64_t JLinkLBSliceLimit(void)
{
   for (;;)
   {
      uint64_t now = lb_ns(lbCycles);
      uint64_t target = lbFrameEnd;
      uint64_t need;

      JLinkLBRelease(now);
      if (now >= lbFrameEnd)
         return 0;
      if (lbGrant != RETRO_LINK_UNBOUNDED && lbGrant < target)
         target = lbGrant;
      if (lbPendCount > 0 && lbPending[lbPendHead].tick < target)
         target = lbPending[lbPendHead].tick;
      need = lb_cycles_for(target);
      if (need > lbCycles)
         return need - lbCycles;
      /* At the grant: the slice that reached it may have finished an
       * instruction past it, which counts as standing on it. */
      JLinkLBAdvance(lbGrant > lbLocal ? lbGrant : lbLocal, lbFrameEnd);
   }
}

void JLinkLBSliceRan(uint64_t risc_cycles)
{
   lbCycles += risc_cycles;
}

void JLinkLBLand(void)
{
   if (lbHandle && lbInRun)
      JLinkLBRelease(lb_ns(lbCycles));
}

void JLinkLBRunEnd(void)
{
   uint64_t safe;
   if (!lbHandle)
      return;
   /* Frame-end publish at the frame-end tick, even when the last slice
    * finished an instruction past it; the cycles past it carry over. */
   safe = lbSafe > lbFrameEnd ? lbSafe : lbFrameEnd;
   lbSafe = safe;
   lbLocal = lbFrameEnd;
   lbGrant = lbLink->advance(lbHandle, lbFrameEnd, safe, lbFrameEnd, NULL);
   JLinkLBDrain();
   lbEdge = lbFrameEnd;
   lbInRun = 0;
}

double JLinkLBSpanUsec(void)
{
   return (double)(lbRate ? lbSpan : lbWantSpan) / 1000.0;
}

size_t JLinkLBStateSize(void)
{
   return 4 + 8 * 7 + 4 + 4 + JLINK_LB_PENDING * 9;
}

size_t JLinkLBStateSave(uint8_t *buf)
{
   uint8_t *start = buf;
   uint32_t magic = JLINK_LB_STATE_MAGIC;
   uint32_t count = lbPendCount;
   uint32_t pad = 0;
   uint32_t i;
   STATE_SAVE_VAR(buf, magic);
   STATE_SAVE_VAR(buf, lbRate);
   STATE_SAVE_VAR(buf, lbSpan);
   STATE_SAVE_VAR(buf, lbCycles);
   STATE_SAVE_VAR(buf, lbEdge);
   STATE_SAVE_VAR(buf, lbSafe);
   STATE_SAVE_VAR(buf, lbLocal);
   STATE_SAVE_VAR(buf, lbGrant);
   STATE_SAVE_VAR(buf, count);
   STATE_SAVE_VAR(buf, pad);
   for (i = 0; i < JLINK_LB_PENDING; i++)
   {
      uint64_t tick = 0;
      uint8_t byte = 0;
      if (i < lbPendCount)
      {
         tick = lbPending[(lbPendHead + i) % JLINK_LB_PENDING].tick;
         byte = lbPending[(lbPendHead + i) % JLINK_LB_PENDING].byte;
      }
      STATE_SAVE_VAR(buf, tick);
      STATE_SAVE_VAR(buf, byte);
   }
   return (size_t)(buf - start);
}

/* Returns 0 and changes nothing when the block is not ours. */
size_t JLinkLBStateLoad(const uint8_t *buf)
{
   const uint8_t *start = buf;
   uint32_t magic, count, pad, i;
   STATE_LOAD_VAR(buf, magic);
   if (magic != JLINK_LB_STATE_MAGIC)
      return 0;
   STATE_LOAD_VAR(buf, lbRate);
   STATE_LOAD_VAR(buf, lbSpan);
   STATE_LOAD_VAR(buf, lbCycles);
   STATE_LOAD_VAR(buf, lbEdge);
   STATE_LOAD_VAR(buf, lbSafe);
   STATE_LOAD_VAR(buf, lbLocal);
   STATE_LOAD_VAR(buf, lbGrant);
   STATE_LOAD_VAR(buf, count);
   STATE_LOAD_VAR(buf, pad);
   (void)pad;
   if (count > JLINK_LB_PENDING)
      count = JLINK_LB_PENDING;
   lbPendHead = 0;
   lbPendCount = count;
   for (i = 0; i < JLINK_LB_PENDING; i++)
   {
      uint64_t tick;
      uint8_t byte;
      STATE_LOAD_VAR(buf, tick);
      STATE_LOAD_VAR(buf, byte);
      lbPending[i].tick = tick;
      lbPending[i].byte = byte;
   }
   lbInRun = 0;
   /* Membership comes back with the session's own state. */
   JLinkLBRefreshPeers();
   return (size_t)(buf - start);
}
