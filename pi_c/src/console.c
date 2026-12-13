/* console.c - command input: the terminal (console thread) and UDP (udp thread).
 *
 * Both threads only turn text lines into Cmd items for the control thread; nothing here
 * touches the controller. A few commands that only affect the display are handled here:
 *   quit / exit   stop everything (the control thread disarms the STM32 first)
 *   quiet         stop the periodic status line;  verbose  turn it back on
 *   status        print one status line now
 * The UDP port (127.0.0.1 only) is what the web GUI bridge (python -m heli gui --core c) uses.
 */
#define _DEFAULT_SOURCE
#include "app.h"

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <poll.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static void dispatch(App *a, char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    size_t n = strlen(line);
    while (n && (line[n - 1] == '\n' || line[n - 1] == '\r' || line[n - 1] == ' ')) line[--n] = 0;
    if (!n) return;
    if (!strcmp(line, "quit") || !strcmp(line, "exit") || !strcmp(line, "q")) {
        app_msg(a, "quitting: motor off");
        a->quit = 1;
    } else if (!strcmp(line, "quiet")) {
        a->verbose = false;
    } else if (!strcmp(line, "verbose")) {
        a->verbose = true;
    } else if (!strcmp(line, "status")) {
        status_print(a);
    } else {
        app_command(a, line);
    }
}

/* splits a buffer into lines and dispatches each */
static void dispatch_lines(App *a, char *buf)
{
    char *save = NULL;
    for (char *l = strtok_r(buf, "\n", &save); l; l = strtok_r(NULL, "\n", &save)) dispatch(a, l);
}

void *console_thread(void *arg)
{
    App *a = arg;
    char line[512];
    size_t len = 0;
    while (!a->quit) {
        struct pollfd p = {.fd = STDIN_FILENO, .events = POLLIN};
        if (poll(&p, 1, 200) <= 0) continue;
        ssize_t n = read(STDIN_FILENO, line + len, sizeof line - 1 - len);
        if (n <= 0) break;                       /* stdin closed: keep running without it */
        len += (size_t)n;
        line[len] = 0;
        char *nl;
        while ((nl = strchr(line, '\n'))) {
            *nl = 0;
            dispatch(a, line);
            size_t used = (size_t)(nl - line) + 1;
            memmove(line, nl + 1, len - used + 1);
            len -= used;
        }
        if (len >= sizeof line - 1) len = 0;    /* overlong line: drop it */
    }
    return NULL;
}

void *udp_cmd_thread(void *arg)
{
    App *a = arg;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        app_msg(a, "udp: socket: %s", strerror(errno));
        return NULL;
    }
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in addr = {.sin_family = AF_INET, .sin_port = htons((uint16_t)a->udp_cmd_port)};
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd, (struct sockaddr *)&addr, sizeof addr) != 0) {
        app_msg(a, "udp: can't bind 127.0.0.1:%d: %s", a->udp_cmd_port, strerror(errno));
        close(fd);
        return NULL;
    }
    char buf[2048];
    while (!a->quit) {
        struct pollfd p = {.fd = fd, .events = POLLIN};
        if (poll(&p, 1, 200) <= 0) continue;
        ssize_t n = recv(fd, buf, sizeof buf - 1, 0);
        if (n <= 0) continue;
        buf[n] = 0;
        dispatch_lines(a, buf);
    }
    close(fd);
    return NULL;
}
