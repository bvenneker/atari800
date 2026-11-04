/*
 * cartbridge.c - forward $D5xx accesses to a real cartridge via an
 *                Arduino Mega 2560 (firmware: cart_bridge.ino)
 *
 * Protocol (115200 8N1, binary):
 *   'P'             -> 'K' <version>      ping / sync
 *   'W' <lo> <val>  -> (no reply)         write cycle to $D5<lo>
 *   'R' <lo>        -> <val>              read cycle from $D5<lo>
 *
 * Usage: atari800 -cartbridge /dev/ttyACM0 program.xex
 */

#include "config.h"
#include <stdio.h>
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

int CARTBRIDGE_enabled = FALSE;

static int fd = -1;
static char device[256];
static UBYTE last_read[256];   /* returned for side-effect-free (monitor) reads */
static unsigned long n_reads, n_writes, n_timeouts;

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
	tio.c_cc[VMIN] = 1;
	tio.c_cc[VTIME] = 0;
	tcsetattr(fd, TCSANOW, &tio);

	/* Opening the port resets the Mega (DTR); wait for the bootloader. */
	Log_print("cartbridge: waiting for Arduino on %s ...", dev);
	sleep(2);
	tcflush(fd, TCIOFLUSH);

	for (i = 0; i < 5; i++) {
		UBYTE ping = 'P';
		UBYTE reply[2];
		if (!write_all(&ping, 1))
			break;
		if (read_all(reply, 2, 500) && reply[0] == 'K') {
			Log_print("cartbridge: connected (firmware v%d)", reply[1]);
			return TRUE;
		}
		tcflush(fd, TCIFLUSH);
	}

	Log_print("cartbridge: no answer from Arduino on %s", dev);
	close(fd); fd = -1;
	return FALSE;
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
		else {
			if (strcmp(argv[i], "-help") == 0)
				Log_print("\t-cartbridge <dev> Forward $D5xx to a real cart via Arduino (e.g. /dev/ttyACM0)");
			argv[j++] = argv[i];
		}
	}
	*argc = j;

	if (device[0] != '\0') {
		memset(last_read, 0xff, sizeof(last_read));
		if (!open_port(device))
			return FALSE;
		CARTBRIDGE_enabled = TRUE;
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
		if (n_timeouts <= 10)
			Log_print("cartbridge: read $%04X timed out", addr);
		tcflush(fd, TCIFLUSH);
		return 0xff;
	}
	last_read[lo] = val;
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
	write_all(cmd, 3);
}
