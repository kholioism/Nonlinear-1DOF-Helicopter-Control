/* link.c - UART link to the STM32 (the same frames as firmware/src/main.c).
 *
 * Frame: COBS( type | payload | crc16_le ) 0x00, see docs/protocol.md and protocol.h.
 * The rx thread decodes every byte as it arrives and keeps only the NEWEST state packet in a
 * one-slot mailbox: if the control thread was late, older samples are stale and are dropped
 * (counted in `dropped`). The control thread sends one COMMAND per STATE it handles.
 */
#define _DEFAULT_SOURCE
#include "app.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static speed_t baud_const(int baud)
{
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return 0;
    }
}

static void link_init_common(Link *l, int fd)
{
    memset(l, 0, sizeof *l);
    l->fd = fd;
    pthread_mutex_init(&l->wlock, NULL);
    pthread_mutex_init(&l->m, NULL);
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&l->cv, &ca);
    pthread_condattr_destroy(&ca);
}

int link_open_serial(Link *l, const char *port, int baud, char *err, size_t errlen)
{
    speed_t sp = baud_const(baud);
    if (!sp) {
        snprintf(err, errlen, "unsupported baud rate %d", baud);
        return -1;
    }
    int fd = open(port, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        snprintf(err, errlen, "%s: %s (is the UART enabled and are you in the dialout group?)", port,
                 strerror(errno));
        return -1;
    }
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) {
        snprintf(err, errlen, "%s: not a serial port (%s)", port, strerror(errno));
        close(fd);
        return -1;
    }
    cfmakeraw(&tio);                     /* 8N1, no echo, no flow control, binary-safe */
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | CRTSCTS);
    tio.c_cc[VMIN] = 0;                  /* reads return what is there; poll() does the waiting */
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        snprintf(err, errlen, "%s: tcsetattr: %s", port, strerror(errno));
        close(fd);
        return -1;
    }
    tcflush(fd, TCIOFLUSH);
    link_init_common(l, fd);
    return 0;
}

void link_attach_fd(Link *l, int fd) { link_init_common(l, fd); }

void link_close(Link *l)
{
    if (l->fd >= 0) close(l->fd);
    l->fd = -1;
}

/* one complete frame (bytes between delimiters) -> mailbox */
static void handle_frame(Link *l, const uint8_t *frame, size_t n)
{
    uint8_t raw[64];
    size_t len = cobs_decode(frame, n, raw);
    if (len != sizeof(StateMsg) + 2) {
        l->crc_errors++;
        return;
    }
    uint16_t crc = (uint16_t)(raw[len - 2] | (raw[len - 1] << 8));
    if (crc != crc16_ccitt(raw, len - 2) || raw[0] != MSG_STATE) {
        l->crc_errors++;
        return;
    }
    StateMsg m;
    memcpy(&m, raw, sizeof m);           /* packed, little-endian on both sides */
    pthread_mutex_lock(&l->m);
    if (l->have) l->dropped++;           /* the previous one was never used: stale */
    l->latest = m;
    l->have = true;
    l->frames++;
    pthread_cond_signal(&l->cv);
    pthread_mutex_unlock(&l->m);
}

void *link_rx_thread(void *arg)
{
    App *a = arg;
    Link *l = &a->link;
    uint8_t frame[64], buf[256];
    size_t flen = 0;
    bool overflow = false;
    while (!a->quit) {
        struct pollfd p = {.fd = l->fd, .events = POLLIN};
        int r = poll(&p, 1, 100);        /* wake up regularly to see the quit flag */
        if (r <= 0) continue;
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            if (!a->quit) app_msg(a, "serial link closed");
            break;
        }
        ssize_t n = read(l->fd, buf, sizeof buf);
        if (n <= 0) continue;
        for (ssize_t i = 0; i < n; i++) {
            uint8_t b = buf[i];
            if (b == 0) {
                if (flen > 0 && !overflow) handle_frame(l, frame, flen);
                else if (overflow) l->crc_errors++;
                flen = 0;
                overflow = false;
            } else if (flen < sizeof frame) {
                frame[flen++] = b;
            } else {
                overflow = true;         /* lost sync: drop until the next delimiter */
            }
        }
    }
    return NULL;
}

bool link_wait_state(Link *l, StateMsg *out, double timeout_s)
{
    struct timespec dl;
    clock_gettime(CLOCK_MONOTONIC, &dl);
    long ns = dl.tv_nsec + (long)(timeout_s * 1e9);
    dl.tv_sec += ns / 1000000000L;
    dl.tv_nsec = ns % 1000000000L;
    pthread_mutex_lock(&l->m);
    while (!l->have) {
        if (pthread_cond_timedwait(&l->cv, &l->m, &dl) == ETIMEDOUT) break;
    }
    bool ok = l->have;
    if (ok) {
        *out = l->latest;
        l->have = false;
    }
    pthread_mutex_unlock(&l->m);
    return ok;
}

void link_send_command(Link *l, uint16_t seq, uint16_t esc_us, uint8_t flags)
{
    CommandMsg c = {.type = MSG_COMMAND, .seq = seq, .esc_us = esc_us, .flags = flags};
    uint8_t raw[sizeof c + 2], enc[sizeof raw + 3];
    memcpy(raw, &c, sizeof c);
    uint16_t crc = crc16_ccitt(raw, sizeof c);
    raw[sizeof c] = (uint8_t)(crc & 0xFF);
    raw[sizeof c + 1] = (uint8_t)(crc >> 8);
    size_t n = cobs_encode(raw, sizeof raw, enc);
    enc[n++] = 0;
    pthread_mutex_lock(&l->wlock);
    size_t off = 0;
    while (off < n && l->fd >= 0) {
        ssize_t w = write(l->fd, enc + off, n - off);
        if (w < 0) {
            if (errno == EINTR) continue;
            break;
        }
        off += (size_t)w;
    }
    pthread_mutex_unlock(&l->wlock);
}
