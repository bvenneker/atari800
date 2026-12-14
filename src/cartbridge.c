/*
 * cartbridge.c - forward $D5xx accesses to a real cartridge via an
 *                Arduino Mega 2560 (firmware: cart_bridge.ino)
 *
 * Protocol (115200 8N1, binary):
 *   'P'             -> 'K' <version>      ping / sync
 *   'W' <lo> <val>  -> (no reply)         write cycle to $D5<lo>
 *   'R' <lo>        -> <val>              read cycle from $D5<lo>
 *   'S' <val>       -> 'S' <rtr>          start byte: Mega waits up to 1 s for
 *                                         RTR, then writes <val> to $D502;
 *                                         <rtr> = 1 if RTR was seen (fw v4+)
 *
 * Usage: atari800 -cartbridge /dev/ttyACM0 [-cartbridge-debug <0|1|2>] program.xex
 *   debug 0: quiet
 *   debug 1: (default) data written to / read from $D502, and RTR/RTS changes
 *   debug 2: every $D5xx access
 *   -cartbridge-startbyte <n>    let the Mega send <n> to $D502 when the
 *                                emulator connects (decimal, $hex or 0xhex)
 * Debug lines go to stderr, unbuffered, with a timestamp in seconds.
 */

#include "config.h"
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/select.h>
#include <sys/time.h>

#include "atari.h"
#include "log.h"
#include "cartbridge.h"

#define BRIDGE_TIMEOUT_MS 500
#define DATA_REG 0x02          /* $D502: data register ('165 / '595) */

/* Status bits: $D500 bit 0 = RTR, $D501 bit 1 = RTS (only A0/A1 decoded) */

int CARTBRIDGE_enabled = FALSE;

static int fd = -1;
static char device[256];
static UBYTE last_read[256];   /* returned for side-effect-free (monitor) reads */
static unsigned long n_reads, n_writes, n_timeouts;
static int debug_level = 1;
static int start_byte = -1;        /* -1 = no start byte */
static int last_rtr = -1, last_rts = -1;
static struct timeval t_start;

static double elapsed(void)
{
	struct timeval now;
	gettimeofday(&now, NULL);
	return (now.tv_sec - t_start.tv_sec) + (now.tv_usec - t_start.tv_usec) / 1e6;
}

static void dbg(const char *fmt, ...)
{
	va_list ap;
	fprintf(stderr, "[%9.3f] ", elapsed());
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	fputc('\n', stderr);
	fflush(stderr);
}

/* "103 $67 %01100111 'g'" */
static const char *fmt_byte(UBYTE v)
{
	static char buf[40];
	char bits[9];
	int i;
	for (i = 0; i < 8; i++)
		bits[i] = (v & (0x80 >> i)) ? '1' : '0';
	bits[8] = '\0';
	sprintf(buf, "%3d $%02X %%%s '%c'", v, v, bits, (v >= 32 && v < 127) ? v : '.');
	return buf;
}

/* Report status bits when they change (always shown with debug >= 1). */
static void track_status(UBYTE lo, UBYTE val)
{
	if ((lo & 0x03) == 0x00) {
		int rtr = val & 0x01;
		if (rtr != last_rtr) {
			dbg("RTR %s%d  %s", last_rtr < 0 ? "" : (rtr ? "0 -> " : "1 -> "), rtr,
			    rtr ? "(ESP32 ready to receive)" : "(ESP32 busy)");
			last_rtr = rtr;
		}
	}
	else if ((lo & 0x03) == 0x01) {
		int rts = (val >> 1) & 0x01;
		if (rts != last_rts) {
			dbg("RTS %s%d  %s", last_rts < 0 ? "" : (rts ? "0 -> " : "1 -> "), rts,
			    rts ? "(ESP32 has a byte ready in $D502)" : "(no byte waiting)");
			last_rts = rts;
		}
	}
}

static int write_all(const UBYTE *buf, int len)
{
	while (len > 0) {
		ssize_t n = write(fd, buf, len);
		if (n < 0) {
			if (errno == EINTR) continue;
			return FALSE;
		}
		buf += n;
		len -= n;
	}
	return TRUE;
}

/* Read exactly len bytes, or fail after timeout_ms. */
static int read_all(UBYTE *buf, int len, int timeout_ms)
{
	while (len > 0) {
		fd_set rfds;
		struct timeval tv;
		ssize_t n;
		int r;

		FD_ZERO(&rfds);
		FD_SET(fd, &rfds);
		tv.tv_sec = timeout_ms / 1000;
		tv.tv_usec = (timeout_ms % 1000) * 1000;
		r = select(fd + 1, &rfds, NULL, NULL, &tv);
		if (r < 0) {
			if (errno == EINTR) continue;
			return FALSE;
		}
		if (r == 0)
			return FALSE;      /* timeout */
		n = read(fd, buf, len);
		if (n <= 0) {
			if (n < 0 && errno == EINTR) continue;
			return FALSE;
		}
		buf += n;
		len -= n;
	}
	return TRUE;
}

static int fw_version;

static int ping_arduino(int timeout_ms)
{
	UBYTE ping = 'P';
	UBYTE reply[2];
	if (!write_all(&ping, 1))
		return FALSE;
	if (read_all(reply, 2, timeout_ms) && reply[0] == 'K') {
		fw_version = reply[1];
		return TRUE;
	}
	return FALSE;
}

static int open_port(const char *dev)
{
	struct termios tio;
	int i;

	fd = open(dev, O_RDWR | O_NOCTTY);
	if (fd < 0) {
		Log_print("cartbridge: cannot open %s: %s", dev, strerror(errno));
		return FALSE;
	}

	if (tcgetattr(fd, &tio) < 0) {
		Log_print("cartbridge: tcgetattr failed: %s", strerror(errno));
		close(fd); fd = -1;
		return FALSE;
	}
	cfmakeraw(&tio);
	cfsetispeed(&tio, B115200);
	cfsetospeed(&tio, B115200);
	tio.c_cflag |= CLOCAL | CREAD;
	tio.c_cflag &= ~CRTSCTS;
	/* Keep DTR asserted when the port is closed. Then the next time the
	   port is opened DTR does not toggle, so the Mega is not reset again.
	   (The very first open after plugging in the USB cable still resets it.) */
	tio.c_cflag &= ~HUPCL;
	tio.c_cc[VMIN] = 1;
	tio.c_cc[VTIME] = 0;
	tcsetattr(fd, TCSANOW, &tio);

	/* Ask right away: if the Mega was not reset it answers immediately. */
	tcflush(fd, TCIOFLUSH);
	if (ping_arduino(300)) {
		Log_print("cartbridge: connected without reset (firmware v%d)", fw_version);
		return TRUE;
	}

	/* No answer: it is probably rebooting (DTR reset). Wait for the bootloader. */
	Log_print("cartbridge: Arduino is resetting, waiting ...");
	sleep(2);
	tcflush(fd, TCIOFLUSH);
	for (i = 0; i < 5; i++) {
		if (ping_arduino(500)) {
			Log_print("cartbridge: connected after reset (firmware v%d)", fw_version);
			return TRUE;
		}
		tcflush(fd, TCIFLUSH);
	}

	Log_print("cartbridge: no answer from Arduino on %s", dev);
	close(fd); fd = -1;
	return FALSE;
}

/* Ask the Mega to send the start byte (it waits for RTR itself). */
static void send_start_byte(void)
{
	UBYTE cmd[2];
	UBYTE reply[2];

	if (fw_version < 4) {
		Log_print("cartbridge: firmware v%d can't send a start byte, flash cart_bridge.ino v4 or newer", fw_version);
		return;
	}
	cmd[0] = 'S';
	cmd[1] = (UBYTE) start_byte;
	if (debug_level >= 1)
		dbg("Start byte %s: Mega waits for RTR, then writes it to $D502", fmt_byte((UBYTE) start_byte));
	if (!write_all(cmd, 2) || !read_all(reply, 2, 2000) || reply[0] != 'S') {
		dbg("Start byte: no confirmation from Mega");
		tcflush(fd, TCIFLUSH);
		return;
	}
	n_writes++;
	if (reply[1])
		dbg("Start byte %d sent to $D502 (ESP32 was ready, RTR = 1)", start_byte);
	else
		dbg("Start byte %d sent to $D502 after 1 s WITHOUT RTR (ESP32 not ready?)", start_byte);
}

int CARTBRIDGE_Initialise(int *argc, char *argv[])
{
	int i, j;
	device[0] = '\0';

	for (i = j = 1; i < *argc; i++) {
		int i_a = (i + 1 < *argc);
		if (strcmp(argv[i], "-cartbridge") == 0) {
			if (i_a) {
				strncpy(device, argv[++i], sizeof(device) - 1);
				device[sizeof(device) - 1] = '\0';
			}
			else {
				Log_print("Missing argument for '%s'", argv[i]);
				return FALSE;
			}
		}
		else if (strcmp(argv[i], "-cartbridge-startbyte") == 0) {
			char *end;
			const char *v;
			int base = 0;
			if (!i_a) {
				Log_print("Missing argument for '%s'", argv[i]);
				return FALSE;
			}
			v = argv[++i];
			if (*v == '$') {
				v++;
				base = 16;
			}
			start_byte = (int) strtol(v, &end, base);
			if (*v == '\0' || *end != '\0' || start_byte < 0 || start_byte > 255) {
				Log_print("cartbridge: invalid start byte '%s' (use 0-255, $00-$FF or 0x00-0xFF)", argv[i]);
				return FALSE;
			}
		}
		else if (strcmp(argv[i], "-cartbridge-debug") == 0) {
			if (i_a)
				debug_level = atoi(argv[++i]);
			else {
				Log_print("Missing argument for '%s'", argv[i]);
				return FALSE;
			}
		}
		else {
			if (strcmp(argv[i], "-help") == 0) {
				Log_print("\t-cartbridge <dev> Forward $D5xx to a real cart via Arduino (e.g. /dev/ttyACM0)");
				Log_print("\t-cartbridge-debug <n> 0=quiet, 1=$D502 data + RTR/RTS changes (default), 2=all $D5xx");
				Log_print("\t-cartbridge-startbyte <n> Mega sends <n> to $D502 (after RTR) when the emulator connects");
			}
			argv[j++] = argv[i];
		}
	}
	*argc = j;

	if (device[0] != '\0') {
		gettimeofday(&t_start, NULL);
		memset(last_read, 0xff, sizeof(last_read));
		if (!open_port(device))
			return FALSE;
		CARTBRIDGE_enabled = TRUE;
		if (start_byte >= 0)
			send_start_byte();
	}
	return TRUE;
}

void CARTBRIDGE_Exit(void)
{
	if (fd >= 0) {
		Log_print("cartbridge: %lu reads, %lu writes, %lu timeouts",
		          n_reads, n_writes, n_timeouts);
		close(fd);
		fd = -1;
	}
	CARTBRIDGE_enabled = FALSE;
}

UBYTE CARTBRIDGE_GetByte(UWORD addr, int no_side_effects)
{
	UBYTE cmd[2];
	UBYTE val;
	UBYTE lo = (UBYTE)(addr & 0xff);

	/* Monitor/debugger peeks must not touch the shift registers. */
	if (no_side_effects || fd < 0)
		return last_read[lo];

	cmd[0] = 'R';
	cmd[1] = lo;
	n_reads++;
	if (!write_all(cmd, 2) || !read_all(&val, 1, BRIDGE_TIMEOUT_MS)) {
		n_timeouts++;
		if (n_timeouts <= 10 || debug_level >= 1)
			dbg("TIMEOUT reading $%04X (no answer from Arduino)", addr);
		tcflush(fd, TCIFLUSH);
		return 0xff;
	}
	last_read[lo] = val;

	if (debug_level >= 2)
		dbg("Atari <- $%04X: %s", addr, fmt_byte(val));
	else if (debug_level == 1 && (lo & 0x03) == DATA_REG)
		dbg("Atari <- $%04X: %s   (from ESP32)", addr, fmt_byte(val));
	if (debug_level >= 1)
		track_status(lo, val);
	return val;
}

void CARTBRIDGE_PutByte(UWORD addr, UBYTE byte)
{
	UBYTE cmd[3];

	if (fd < 0)
		return;
	cmd[0] = 'W';
	cmd[1] = (UBYTE)(addr & 0xff);
	cmd[2] = byte;
	n_writes++;
	if (!write_all(cmd, 3))
		dbg("ERROR writing to Arduino: %s", strerror(errno));

	if (debug_level >= 2)
		dbg("Atari -> $%04X: %s", addr, fmt_byte(byte));
	else if (debug_level == 1 && (cmd[1] & 0x03) == DATA_REG)
		dbg("Atari -> $%04X: %s   (to ESP32)", addr, fmt_byte(byte));
}
