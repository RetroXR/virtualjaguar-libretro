/* jlink_linkbus.h -- the JagLink cable carried by the frontend's link bus
 * (RETRO_ENVIRONMENT_GET_LINK_INTERFACE, libretro/RetroArch#19454).
 *
 * The other transports join two emulators in two processes and pay for it
 * in wall-clock waits; this one joins two cores in ONE process on emulated
 * time, so a byte lands on the same emulated microsecond every run. */
#ifndef __JLINK_LINKBUS_H__
#define __JLINK_LINKBUS_H__

#include <stdint.h>
#include "link_interface.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Protocol id on the bus: a Jaguar's JERRY UART, one byte per message. */
#define JLINK_LB_PROTOCOL "jag-uart-1"

/* Remember the frontend's bus (NULL if it has none).  From retro_init. */
void JLinkLBSetInterface(const struct retro_link_interface *link);
int  JLinkLBAvailable(void);

int  JLinkLBAttach(void);
void JLinkLBDetach(void);
/* Attached AND cabled to at least one other console. */
int  JLinkLBCabled(void);

/* A character started shifting out of this console's UART; its stop bit
 * is usecAhead away, and that is when the partner holds it. */
void JLinkLBSendAt(uint8_t b, double usecAhead);

/* Emulated time moved on by `usec`: called once per execution slice from
 * JaguarExecuteNew.  Rendezvouses with the peers when the grant runs out and
 * hands every byte whose tick has come round to the RX ring. */
void JLinkLBSlice(double usec);

/* Nonzero while a bus port is attached, so the slice hook costs one load
 * when nothing is. */
extern int jlinkLBAttached;

#ifdef __cplusplus
}
#endif

#endif
