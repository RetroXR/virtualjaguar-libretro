/* jlink_linkbus.h -- the JagLink cable carried by the frontend's link bus
 * (RETRO_ENVIRONMENT_GET_LINK_INTERFACE, link interface v1).
 *
 * The other transports join two emulators in two processes and pay for it
 * in wall-clock waits; this one joins two cores in ONE process on emulated
 * time, so a byte lands on the same emulated nanosecond every run. */
#ifndef __JLINK_LINKBUS_H__
#define __JLINK_LINKBUS_H__

#include <stdint.h>
#include <stddef.h>
#include <libretro.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Protocol id on the bus: a Jaguar's JERRY UART, one byte per message. */
#define JLINK_LB_PROTOCOL RETRO_LINK_PROTOCOL_JAG_UART

/* Remember the frontend's bus (NULL if it has none).  From retro_init. */
void JLinkLBSetInterface(const struct retro_link_interface *link);
int  JLinkLBAvailable(void);

/* The RISC clock rate and the retro_run span in ns; latched by the first
 * retro_run after an attach. */
void JLinkLBSetTiming(uint64_t risc_rate, uint64_t span_ns);

int  JLinkLBAttach(void);
void JLinkLBDetach(void);
/* Attached AND cabled to at least one other console. */
int  JLinkLBCabled(void);
/* Attached: retro_run covers the fixed span (JLinkLBRunBegin..RunEnd). */
int  JLinkLBActive(void);

/* A character started shifting out of this console's UART; its stop bit
 * is usecAhead away, and that is when the partner holds it. */
void JLinkLBSendAt(uint8_t b, double usecAhead);

/* retro_run: the frame-start advance, then slices of at most
 * JLinkLBSliceLimit() RISC cycles (0 = the span is done), each counted with
 * JLinkLBSliceRan() before its event fires and landed with JLinkLBLand()
 * after, then the frame-end publish. */
void     JLinkLBRunBegin(void);
uint64_t JLinkLBSliceLimit(void);
void     JLinkLBSliceRan(uint64_t risc_cycles);
void     JLinkLBLand(void);
void     JLinkLBRunEnd(void);
double   JLinkLBSpanUsec(void);

/* The driver's state: clock, promise and the bytes not yet landed. */
size_t JLinkLBStateSize(void);
size_t JLinkLBStateSave(uint8_t *buf);
size_t JLinkLBStateLoad(const uint8_t *buf);

/* Nonzero while a bus port is attached. */
extern int jlinkLBAttached;

#ifdef __cplusplus
}
#endif

#endif
