/*
 * tm_responder.c  —  TCP responder daemon (Raspberry Pi side)  v3
 * ================================================================
 *
 * Thread model (v3):
 *
 *   main thread
 *     └─ simulation_tick() loop          (your application code)
 *
 *   server_thread  [detached]
 *     └─ accept() loop — spawns one client_thread per connection
 *
 *   client_thread  [detached, one per PC]
 *     ├─ READ   — executes inline, returns immediately
 *     ├─ WRITE  — executes inline, returns immediately
 *     ├─ STOP   — sets cread_running=0, returns immediately
 *     └─ CREAD  — spawns cread_thread, then keeps listening
 *
 *   cread_thread  [detached, one per active CREAD]
 *     └─ timed read loop — sends data every interval_ms
 *        exits when cread_running==0 (set by STOP in client_thread)
 *
 * Key improvement over v2:
 *   CREAD now runs in its own thread. client_thread stays in the
 *   recv loop so it can receive STOP (or any other command) while
 *   CREAD is streaming. Previously CREAD blocked client_thread,
 *   making STOP unreliable and READ/WRITE impossible during streaming.
 *
 * Address safety:
 *   load_maps() parses /proc/self/maps at startup and on every new
 *   client connection. is_readable() / is_writable() validate every
 *   address before memcpy to prevent segfaults.
 */

#include "tm_responder.h"
#include "tm_protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <signal.h>


/* ══════════════════════════════════════════════════════════════════
   TYPES
   ══════════════════════════════════════════════════════════════════ */

typedef struct {
    int      fd;
    char     peer_ip[INET_ADDRSTRLEN];

    /* Shared between client_thread and cread_thread.
     * Set to 0 by STOP handler; read by cread loop. */
    volatile int cread_running;

    /* Mutex protects cread_running and the send socket during CREAD.
     * client_thread holds it only briefly (to flip cread_running).
     * cread_thread holds it only during send(). */
    pthread_mutex_t send_mutex;
} ClientCtx;

/* Arguments passed to cread_thread */
typedef struct {
    ClientCtx *ctx;
    uint32_t   address;
    uint32_t   num_bytes;
    uint32_t   interval_ms;
} CreadArgs;

/* Memory range from /proc/self/maps */
#define MAX_RANGES 256
typedef struct {
    uintptr_t start;
    uintptr_t end;
    char      perms[8];
} MemRange;


/* ══════════════════════════════════════════════════════════════════
   GLOBALS
   ══════════════════════════════════════════════════════════════════ */

static volatile int    g_running    = 1;
static int             g_server_fd  = -1;
static int             g_port       = TM_RESPONDER_PORT;

static MemRange        g_ranges[MAX_RANGES];
static int             g_range_count = 0;
static pthread_mutex_t g_range_mutex = PTHREAD_MUTEX_INITIALIZER;


/* ══════════════════════════════════════════════════════════════════
   ADDRESS VALIDATION  (/proc/self/maps)
   ══════════════════════════════════════════════════════════════════ */

static void load_maps(void)
{
    FILE *f = fopen("/proc/self/maps", "r");
    if (!f) {
        fprintf(stderr, "[TM] WARNING: cannot open /proc/self/maps\n");
        return;
    }
    pthread_mutex_lock(&g_range_mutex);
    g_range_count = 0;
    char line[256];
    while (fgets(line, sizeof(line), f) && g_range_count < MAX_RANGES) {
        uintptr_t start, end;
        char perms[8] = {0};
        if (sscanf(line, "%lx-%lx %7s", &start, &end, perms) == 3) {
            g_ranges[g_range_count].start = start;
            g_ranges[g_range_count].end   = end;
            strncpy(g_ranges[g_range_count].perms, perms,
                    sizeof(g_ranges[0].perms) - 1);
            g_range_count++;
        }
    }
    pthread_mutex_unlock(&g_range_mutex);
    fclose(f);
    printf("[TM] Loaded %d memory ranges\n", g_range_count);
}

static int is_readable(uintptr_t addr, uint32_t len)
{
    if (!len) return 0;
    uintptr_t end = addr + len;
    pthread_mutex_lock(&g_range_mutex);
    for (int i = 0; i < g_range_count; i++) {
        if (g_ranges[i].start <= addr && end <= g_ranges[i].end) {
            int ok = (g_ranges[i].perms[0] == 'r');
            pthread_mutex_unlock(&g_range_mutex);
            return ok;
        }
    }
    pthread_mutex_unlock(&g_range_mutex);
    return 0;
}

static int is_writable(uintptr_t addr, uint32_t len)
{
    if (!len) return 0;
    uintptr_t end = addr + len;
    pthread_mutex_lock(&g_range_mutex);
    for (int i = 0; i < g_range_count; i++) {
        if (g_ranges[i].start <= addr && end <= g_ranges[i].end) {
            int ok = (g_ranges[i].perms[1] == 'w');
            pthread_mutex_unlock(&g_range_mutex);
            return ok;
        }
    }
    pthread_mutex_unlock(&g_range_mutex);
    return 0;
}


/* ══════════════════════════════════════════════════════════════════
   SOCKET HELPERS
   ══════════════════════════════════════════════════════════════════ */

static ssize_t recv_exact(int fd, uint8_t *buf, size_t n)
{
    size_t got = 0;
    while (got < n) {
        ssize_t r = recv(fd, buf + got, n - got, 0);
        if (r <= 0) return -1;
        got += (size_t)r;
    }
    return (ssize_t)n;
}

/* Safe send — holds the client's send_mutex so CREAD and inline
 * commands never interleave bytes on the same socket. */
static int safe_send(ClientCtx *ctx, const uint8_t *buf, size_t len)
{
    pthread_mutex_lock(&ctx->send_mutex);
    ssize_t sent = send(ctx->fd, buf, len, MSG_NOSIGNAL);
    pthread_mutex_unlock(&ctx->send_mutex);
    return (sent == (ssize_t)len) ? 0 : -1;
}


/* ══════════════════════════════════════════════════════════════════
   COMMAND HANDLERS
   ══════════════════════════════════════════════════════════════════ */

static int handle_read(ClientCtx *ctx, uint32_t address, uint32_t num_bytes)
{
    if (num_bytes == 0 || num_bytes > TM_MAX_PAYLOAD) {
        fprintf(stderr, "[TM] READ: bad size %u\n", num_bytes);
        return -1;
    }

    uintptr_t ptr = (uintptr_t)address;

    if (!is_readable(ptr, num_bytes)) {
        /* Refresh maps and retry once */
        load_maps();
        if (!is_readable(ptr, num_bytes)) {
            fprintf(stderr,
                    "[TM] READ: 0x%08X not readable — sending zeros\n",
                    address);
            uint8_t zeros[TM_MAX_PAYLOAD] = {0};
            uint8_t resp[TM_HEADER_SIZE + TM_MAX_PAYLOAD];
            int len = tm_build_response(resp, sizeof(resp),
                                        CMD_READ, address,
                                        zeros, num_bytes);
            if (len > 0) safe_send(ctx, resp, (size_t)len);
            return -1;
        }
    }

    uint8_t data[TM_MAX_PAYLOAD];
    memcpy(data, (const void *)ptr, num_bytes);

    uint8_t resp[TM_HEADER_SIZE + TM_MAX_PAYLOAD];
    int len = tm_build_response(resp, sizeof(resp),
                                CMD_READ, address, data, num_bytes);
    if (len < 0) return -1;
    return safe_send(ctx, resp, (size_t)len);
}

static int handle_write(ClientCtx *ctx, uint32_t address,
                        const uint8_t *data, uint32_t len)
{
    uint8_t status;
    uintptr_t ptr = (uintptr_t)address;

    if (len == 0 || len > TM_MAX_PAYLOAD) {
        status = STATUS_BAD_LEN;
    } else if (!is_writable(ptr, len)) {
        load_maps();
        if (!is_writable(ptr, len)) {
            fprintf(stderr,
                    "[TM] WRITE: 0x%08X not writable\n", address);
            status = STATUS_BAD_ADDR;
            uint8_t resp[TM_HEADER_SIZE + 1];
            int rl = tm_build_response(resp, sizeof(resp),
                                       CMD_WRITE, address, &status, 1);
            if (rl > 0) safe_send(ctx, resp, (size_t)rl);
            return -1;
        }
        memcpy((void *)ptr, data, len);
        status = STATUS_OK;
    } else {
        memcpy((void *)ptr, data, len);
        status = STATUS_OK;
    }

    uint8_t resp[TM_HEADER_SIZE + 1];
    int rl = tm_build_response(resp, sizeof(resp),
                               CMD_WRITE, address, &status, 1);
    if (rl < 0) return -1;
    return safe_send(ctx, resp, (size_t)rl);
}


/* ══════════════════════════════════════════════════════════════════
   CREAD THREAD  — runs independently from client_thread
   ══════════════════════════════════════════════════════════════════ */

static void *cread_thread(void *arg)
{
    CreadArgs *a   = (CreadArgs *)arg;
    ClientCtx *ctx = a->ctx;
    uint32_t   address     = a->address;
    uint32_t   num_bytes   = a->num_bytes;
    uint32_t   interval_ms = a->interval_ms;
    free(a);

    if (interval_ms < 10)    interval_ms = 10;
    if (interval_ms > 60000) interval_ms = 60000;

    printf("[TM] CREAD thread started  addr=0x%08X  %uB  "
           "every %ums  peer=%s\n",
           address, num_bytes, interval_ms, ctx->peer_ip);

    struct timespec ts;
    ts.tv_sec  = interval_ms / 1000;
    ts.tv_nsec = (interval_ms % 1000) * 1000000L;

    while (ctx->cread_running && g_running) {
        if (handle_read(ctx, address, num_bytes) < 0) {
            /* Socket broken — stop */
            ctx->cread_running = 0;
            break;
        }
        /* Sleep for the interval.
         * nanosleep is interruptible by signals; cread_running is
         * checked again at the top of the loop so STOP takes effect
         * within one interval at most. */
        nanosleep(&ts, NULL);
    }

    printf("[TM] CREAD thread stopped  peer=%s\n", ctx->peer_ip);
    return NULL;
}


/* ══════════════════════════════════════════════════════════════════
   CLIENT THREAD
   ══════════════════════════════════════════════════════════════════ */

static void *client_thread(void *arg)
{
    ClientCtx *ctx = (ClientCtx *)arg;
    printf("[TM] Client connected  peer=%s  fd=%d\n",
           ctx->peer_ip, ctx->fd);

    /* Refresh maps for this connection */
    load_maps();

    uint8_t hbuf[TM_HEADER_SIZE];

    while (g_running) {
        /* Block until next command header arrives.
         * This loop now ALWAYS stays alive — even during CREAD —
         * because CREAD runs in its own thread. */
        ssize_t n = recv_exact(ctx->fd, hbuf, TM_HEADER_SIZE);
        if (n < 0) break;

        TmHeader hdr;
        if (tm_decode_header(hbuf, (size_t)n, &hdr) < 0) {
            fprintf(stderr, "[TM] Bad magic from %s\n", ctx->peer_ip);
            continue;
        }

        printf("[TM] cmd=0x%04X  addr=0x%08X  size=%u  peer=%s\n",
               hdr.cmd_id, hdr.address, hdr.num_bytes, ctx->peer_ip);

        switch (hdr.cmd_id) {

        /* ── READ ─────────────────────────────────────────────── */
        case CMD_READ:
            handle_read(ctx, hdr.address, hdr.num_bytes);
            break;

        /* ── WRITE ────────────────────────────────────────────── */
        case CMD_WRITE: {
            if (hdr.num_bytes == 0 || hdr.num_bytes > TM_MAX_PAYLOAD) {
                uint8_t bad = STATUS_BAD_LEN;
                uint8_t resp[TM_HEADER_SIZE + 1];
                int rl = tm_build_response(resp, sizeof(resp),
                                           CMD_WRITE, hdr.address,
                                           &bad, 1);
                if (rl > 0) safe_send(ctx, resp, (size_t)rl);
                break;
            }
            uint8_t payload[TM_MAX_PAYLOAD];
            if (recv_exact(ctx->fd, payload, hdr.num_bytes) < 0)
                goto client_done;
            handle_write(ctx, hdr.address, payload, hdr.num_bytes);
            break;
        }

        /* ── CREAD ────────────────────────────────────────────── */
        case CMD_CREAD: {
            /* Stop any existing CREAD first */
            ctx->cread_running = 0;
            /* Small yield so a running cread_thread can notice */
            usleep(5000);

            /* Read the extra interval_ms field */
            uint8_t ibuf[4] = {0};
            recv_exact(ctx->fd, ibuf, 4);
            uint32_t interval_ms;
            memcpy(&interval_ms, ibuf, 4);

            /* Arm the flag before spawning the thread */
            ctx->cread_running = 1;

            CreadArgs *ca = malloc(sizeof(CreadArgs));
            if (!ca) { ctx->cread_running = 0; break; }
            ca->ctx         = ctx;
            ca->address     = hdr.address;
            ca->num_bytes   = hdr.num_bytes;
            ca->interval_ms = interval_ms;

            pthread_t tid;
            pthread_attr_t attr;
            pthread_attr_init(&attr);
            pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
            if (pthread_create(&tid, &attr, cread_thread, ca) != 0) {
                perror("[TM] cread pthread_create");
                free(ca);
                ctx->cread_running = 0;
            }
            pthread_attr_destroy(&attr);
            /* client_thread immediately returns to recv loop —
             * it will handle STOP (or a new CREAD) whenever it arrives */
            break;
        }

        /* ── STOP ─────────────────────────────────────────────── */
        case CMD_STOP:
            ctx->cread_running = 0;
            printf("[TM] STOP  peer=%s\n", ctx->peer_ip);
            break;

        default:
            fprintf(stderr, "[TM] Unknown cmd=0x%04X from %s\n",
                    hdr.cmd_id, ctx->peer_ip);
            break;
        }
    }

client_done:
    /* Stop any running CREAD before cleaning up */
    ctx->cread_running = 0;
    printf("[TM] Client disconnected  peer=%s\n", ctx->peer_ip);
    close(ctx->fd);
    pthread_mutex_destroy(&ctx->send_mutex);
    free(ctx);
    return NULL;
}


/* ══════════════════════════════════════════════════════════════════
   SERVER THREAD
   ══════════════════════════════════════════════════════════════════ */

static void *server_thread(void *arg)
{
    (void)arg;
    signal(SIGPIPE, SIG_IGN);

    int sfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sfd < 0) { perror("[TM] socket"); return NULL; }

    int opt = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons((uint16_t)g_port);

    if (bind(sfd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("[TM] bind"); close(sfd); return NULL;
    }
    if (listen(sfd, TM_MAX_CLIENTS) < 0) {
        perror("[TM] listen"); close(sfd); return NULL;
    }

    g_server_fd = sfd;
    printf("[TM] Responder listening on port %d\n", g_port);

    while (g_running) {
        struct sockaddr_in peer_addr;
        socklen_t peer_len = sizeof(peer_addr);

        int cfd = accept(sfd, (struct sockaddr *)&peer_addr, &peer_len);
        if (cfd < 0) {
            if (g_running) perror("[TM] accept");
            break;
        }

        ClientCtx *ctx = calloc(1, sizeof(ClientCtx));
        if (!ctx) { close(cfd); continue; }

        ctx->fd            = cfd;
        ctx->cread_running = 0;
        pthread_mutex_init(&ctx->send_mutex, NULL);
        inet_ntop(AF_INET, &peer_addr.sin_addr,
                  ctx->peer_ip, sizeof(ctx->peer_ip));

        pthread_t tid;
        pthread_attr_t attr;
        pthread_attr_init(&attr);
        pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
        if (pthread_create(&tid, &attr, client_thread, ctx) != 0) {
            perror("[TM] pthread_create");
            close(cfd);
            pthread_mutex_destroy(&ctx->send_mutex);
            free(ctx);
        }
        pthread_attr_destroy(&attr);
    }

    close(sfd);
    return NULL;
}


/* ══════════════════════════════════════════════════════════════════
   PUBLIC API
   ══════════════════════════════════════════════════════════════════ */

int tm_responder_start_port(int port)
{
    g_port    = port;
    g_running = 1;

    load_maps();

    pthread_t tid;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    int rc = pthread_create(&tid, &attr, server_thread, NULL);
    pthread_attr_destroy(&attr);

    if (rc != 0) {
        fprintf(stderr, "[TM] Failed to start server thread: %s\n",
                strerror(rc));
        return -1;
    }
    return 0;
}

int tm_responder_start(void)
{
    return tm_responder_start_port(TM_RESPONDER_PORT);
}

void tm_responder_stop(void)
{
    g_running = 0;
    if (g_server_fd >= 0) {
        close(g_server_fd);
        g_server_fd = -1;
    }
}
