#ifndef CARTBRIDGE_H_
#define CARTBRIDGE_H_

/* cartbridge: forwards $D500-$D5FF accesses to a real cartridge
   driven by an Arduino Mega 2560 over a serial port (Linux/POSIX). */

#include "atari.h"

extern int CARTBRIDGE_enabled;

int CARTBRIDGE_Initialise(int *argc, char *argv[]);
void CARTBRIDGE_Exit(void);
UBYTE CARTBRIDGE_GetByte(UWORD addr, int no_side_effects);
void CARTBRIDGE_PutByte(UWORD addr, UBYTE byte);

#endif /* CARTBRIDGE_H_ */
