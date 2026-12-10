// SPDX-License-Identifier: BSD-3-Clause
/* m2_serial.h -- minimal NON-BLOCKING serial port layer for the streaming host tools.
 * Windows (Win32 API) and POSIX (termios; also works on a pseudo terminal for tests).
 *   m2p_open(name, baud)   "COM5" on Windows, "/dev/ttyUSB0" or a pty path on POSIX
 *   m2p_read(p, buf, max)  returns immediately: bytes read (0 = none available), -1 on error
 *   m2p_write(p, buf, n)   writes all n bytes (blocks as needed), returns n or -1
 *   m2_now_us(), m2_sleep_us(us)
 */
#ifndef M2_SERIAL_H
#define M2_SERIAL_H
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>
typedef struct { HANDLE h; } m2_port;
static m2_port *m2p_open(const char *name, unsigned baud) {
    static m2_port p; char full[64]; DCB dcb; COMMTIMEOUTS to;
    snprintf(full, sizeof full, "\\\\.\\%s", name);
    p.h = CreateFileA(full, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (p.h == INVALID_HANDLE_VALUE) { fprintf(stderr, "cannot open %s (error %lu)\n", name, GetLastError()); return NULL; }
    memset(&dcb, 0, sizeof dcb); dcb.DCBlength = sizeof dcb;
    GetCommState(p.h, &dcb);
    dcb.BaudRate = baud; dcb.ByteSize = 8; dcb.Parity = NOPARITY; dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = 1; dcb.fParity = 0; dcb.fOutxCtsFlow = 0; dcb.fOutxDsrFlow = 0; dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fOutX = 0; dcb.fInX = 0; dcb.fRtsControl = RTS_CONTROL_ENABLE; dcb.fAbortOnError = 0;
    if (!SetCommState(p.h, &dcb)) { fprintf(stderr, "SetCommState failed (error %lu)\n", GetLastError()); CloseHandle(p.h); return NULL; }
    to.ReadIntervalTimeout = MAXDWORD; to.ReadTotalTimeoutMultiplier = 0; to.ReadTotalTimeoutConstant = 0;   /* return at once */
    to.WriteTotalTimeoutMultiplier = 0; to.WriteTotalTimeoutConstant = 5000;
    SetCommTimeouts(p.h, &to);
    SetupComm(p.h, 65536, 65536);
    PurgeComm(p.h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);   /* a stalled reader lets the driver's receive queue overflow */
    return &p;
}
static int m2p_read(m2_port *p, uint8_t *buf, int max) { DWORD n = 0; if (!ReadFile(p->h, buf, (DWORD)max, &n, NULL)) return -1; return (int)n; }
static int m2p_write(m2_port *p, const uint8_t *buf, int n) { DWORD w = 0; if (!WriteFile(p->h, buf, (DWORD)n, &w, NULL) || (int)w != n) return -1; return n; }
static void m2p_close(m2_port *p) { CloseHandle(p->h); }
/* receive-side errors the driver has seen since the last call: 1 = driver queue overrun (host too slow),
   2 = UART/FIFO overrun in the adapter, 8 = framing error on the line, 4 = parity, 16 = break */
static unsigned m2p_comm_errors(m2_port *p) { DWORD e = 0; COMSTAT st; if (!ClearCommError(p->h, &e, &st)) return 0; return (unsigned)e; }
static int64_t m2_now_us(void) { static LARGE_INTEGER f; LARGE_INTEGER c; if (!f.QuadPart) QueryPerformanceFrequency(&f); QueryPerformanceCounter(&c); return (int64_t)(c.QuadPart * 1000000 / f.QuadPart); }
static void m2_sleep_us(int us) {
    /* Windows Sleep() has ~15 ms granularity unless the timer resolution is raised, which would starve the
       sender, so short waits are spun (yielding the CPU) and only long ones really sleep. */
    int64_t end = m2_now_us() + us;
    if (us >= 5000) { Sleep((DWORD)(us / 1000 - 1)); }
    while (m2_now_us() < end) Sleep(0);
}
#else
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <errno.h>
#include <poll.h>
#include <time.h>
#ifdef __linux__
#include <sys/ioctl.h>
#include <asm/ioctls.h>
#endif
typedef struct { int fd; } m2_port;
static m2_port *m2p_open(const char *name, unsigned baud) {
    static m2_port p; struct termios t;
    p.fd = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (p.fd < 0) { perror(name); return NULL; }
    if (tcgetattr(p.fd, &t) == 0) {
        cfmakeraw(&t);
        t.c_cflag |= CLOCAL | CREAD; t.c_cflag &= ~CRTSCTS;
        t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
#ifdef B3000000
        if (baud == 3000000) { cfsetispeed(&t, B3000000); cfsetospeed(&t, B3000000); }
#endif
        tcsetattr(p.fd, TCSANOW, &t);
    }
#ifdef __linux__
    if (baud != 3000000 && baud != 0) {       /* any other rate (6 / 8 / 12 Mbaud for the FT2232H): Linux termios2 with BOTHER */
        struct termios2 { tcflag_t c_iflag, c_oflag, c_cflag, c_lflag; cc_t c_line; cc_t c_cc[19]; speed_t c_ispeed, c_ospeed; } t2;
        if (ioctl(p.fd, TCGETS2, &t2) == 0) {
            t2.c_cflag &= ~(tcflag_t)0010017; t2.c_cflag |= 0010000;       /* CBAUD -> BOTHER */
            t2.c_cflag &= ~((tcflag_t)0010017 << 16);                     /* CIBAUD = 0: input speed = output speed */
            t2.c_ispeed = t2.c_ospeed = baud;
            if (ioctl(p.fd, TCSETS2, &t2) != 0) perror("TCSETS2 (custom baud rate)");
        }
    }
#endif
    (void)baud;
    return &p;
}
static int m2p_read(m2_port *p, uint8_t *buf, int max) {
    ssize_t n = read(p->fd, buf, (size_t)max);
    if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EIO) ? 0 : -1;
    return (int)n;
}
static int m2p_write(m2_port *p, const uint8_t *buf, int n) {
    int done = 0;
    while (done < n) {
        ssize_t w = write(p->fd, buf + done, (size_t)(n - done));
        if (w > 0) done += (int)w;
        else if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) { struct pollfd pf = { p->fd, POLLOUT, 0 }; poll(&pf, 1, 5); }
        else return -1;
    }
    return n;
}
static void m2p_close(m2_port *p) { close(p->fd); }
static unsigned m2p_comm_errors(m2_port *p) { (void)p; return 0; }
static int64_t m2_now_us(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000; }
static void m2_sleep_us(int us) { struct timespec ts; ts.tv_sec = us / 1000000; ts.tv_nsec = (long)(us % 1000000) * 1000; nanosleep(&ts, NULL); }
#endif
#endif
