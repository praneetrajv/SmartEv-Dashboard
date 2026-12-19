/*
 * v2v.c - vehicle-to-vehicle warnings over UDP on 127.0.0.1 (Mission 5)
 * Owner: Person A
 *
 * The parent binds the socket BEFORE fork(), so a packet the child sends
 * can never arrive before anyone is listening.
 * Only the exact payload "BRAKE" is accepted; anything else is dropped.
 */
#define _POSIX_C_SOURCE 200809L
#include "common.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static void fill_addr(struct sockaddr_in *a)
{
    memset(a, 0, sizeof *a);
    a->sin_family = AF_INET;
    a->sin_port   = htons(V2V_PORT);
    inet_pton(AF_INET, V2V_ADDR, &a->sin_addr);
}

int v2v_open_rx(void)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("v2v: socket");
        return -1;
    }
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);

    struct sockaddr_in a;
    fill_addr(&a);
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) {
        perror("v2v: bind (is another smartev running?)");
        close(fd);
        return -1;
    }
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);   /* never block the controller */
    return fd;
}

void v2v_send(const char *msg)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("v2v: socket");
        return;
    }
    struct sockaddr_in a;
    fill_addr(&a);
    if (sendto(fd, msg, strlen(msg), 0, (struct sockaddr *)&a, sizeof a) < 0)
        perror("v2v: sendto");
    close(fd);
}

void v2v_poll(vehicle_t *v, int fd)
{
    char buf[64];

    /* drain every packet waiting this tick */
    for (;;) {
        ssize_t n = recvfrom(fd, buf, sizeof buf - 1, 0, NULL, NULL);
        if (n < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
                perror("v2v: recvfrom");
            break;
        }
        buf[n] = '\0';

        if ((size_t)n == strlen(V2V_MSG_BRAKE) &&
            memcmp(buf, V2V_MSG_BRAKE, (size_t)n) == 0) {
            v->v2v_until = v->t + V2V_HOLD_S;
            v->warnings |= W_V2V_BRAKE;
            logf_t(v, "V2V  BRAKE received -> limit %.0f km/h until t=%u\n",
                   V2V_SPEED_KMH, (unsigned)v->v2v_until);
        } else {
            v->v2v_dropped++;
            logf_t(v, "V2V  dropped packet \"%s\" (%zd bytes)\n", buf, n);
        }
    }

    /* hold expires: active for ticks [received, received + 5) */
    if ((v->warnings & W_V2V_BRAKE) && v->t >= v->v2v_until) {
        v->warnings &= (warn_flags_t)~W_V2V_BRAKE;
        logf_t(v, "V2V  hold ended\n");
    }
}
