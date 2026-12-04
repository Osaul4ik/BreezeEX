/* Host tests for the panel's Logging switch end to end: the config file,
 * the state JSON the panel reads, the form it posts, and the logger.
 * httpd.c is included whole so its static handlers can be called directly. */
#define _GNU_SOURCE
#ifndef SO_NOSIGPIPE
#define SO_NOSIGPIPE 0 /* BSD-only; the server thread is not started here */
#endif
#include "../source/httpd.c"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/wait.h>

/* ---- stand-ins for what httpd.c links against on the console ---- */
const char kWebPage[] = "";
const size_t kWebPageLen = 0;
size_t fc_hist_json(char *buf, size_t cap, int seconds, int max_points) {
    (void)seconds; (void)max_points;
    snprintf(buf, cap, "{}");
    return 2;
}
int fc_fan_restore_locked(app_state *st) { (void)st; return 0; }
int fan_stock_c256(void) { return 91 * 256; }

static int fails;
#define CHECK(cond, ...) \
    do { \
        if (!(cond)) { \
            printf("    FAIL line %d: %s  ", __LINE__, #cond); \
            printf(__VA_ARGS__); \
            printf("\n"); \
            fails++; \
        } \
    } while (0)

static char outfile[] = "/tmp/breeze_stdout_XXXXXX";

/* fc_log prints to stdout: send it to a file to read it back. */
static void capture_start(void) {
    int fd = mkstemp(outfile);
    fflush(stdout);
    dup2(fd, 1);
    close(fd);
}
static char *captured(void) {
    static char buf[8192];
    fflush(stdout);
    FILE *f = fopen(outfile, "r");
    size_t n = f ? fread(buf, 1, sizeof buf - 1, f) : 0;
    buf[n] = 0;
    if (f)
        fclose(f);
    return buf;
}

static void state_init(app_state *st) {
    memset(st, 0, sizeof *st);
    pthread_mutex_init(&st->lock, NULL);
    st->current_setpoint = -1;
    st->console_min = -1;
    st->last_c256 = -1;
    fc_defaults(&st->cfg);
    st->cfg.enabled = 1;
}

/* The state JSON as the panel gets it. */
static const char *state_json(void) {
    static char buf[4096];
    int sv[2];
    socketpair(AF_UNIX, SOCK_STREAM, 0, sv);
    handle_state(sv[0]);
    close(sv[0]);
    ssize_t n = read(sv[1], buf, sizeof buf - 1);
    close(sv[1]);
    buf[n > 0 ? n : 0] = 0;
    return buf;
}

static int json_int(const char *json, const char *key) {
    char pat[64];
    snprintf(pat, sizeof pat, "\"%s\":", key);
    const char *p = strstr(json, pat);
    return p ? atoi(p + strlen(pat)) : -9999;
}

/* ---- tests ---- */

static void t_config_roundtrip(void) {
    mkdir(FC_DATA_DIR, 0755);
    curve_config c, d;
    fc_defaults(&c);
    CHECK(c.log == 1, "log defaults to on");
    c.log = 0;
    c.plateau = 0;
    c.plateau_pct = 33;
    CHECK(fc_config_save(&c) == 0, "save");
    memset(&d, 0, sizeof d);
    fc_config_load(&d);
    CHECK(d.log == 0, "log=%d after a round trip", d.log);
    CHECK(d.plateau == 0 && d.plateau_pct == 33, "plateau settings lost");

    /* a file from before the setting existed: logging stays on */
    FILE *f = fopen(FC_CONFIG_PATH, "w");
    fputs("controller=duty\nenabled=1\nplateau=1\npoint0=50,20\npoint1=80,40\n", f);
    fclose(f);
    fc_config_load(&d);
    CHECK(d.log == 1, "old config without log= gave log=%d", d.log);

    /* any non-zero value is just on */
    f = fopen(FC_CONFIG_PATH, "w");
    fputs("controller=duty\nenabled=1\nlog=7\npoint0=50,20\n", f);
    fclose(f);
    fc_config_load(&d);
    CHECK(d.log == 1, "log=7 gave %d", d.log);
}

static void t_state_json(void) {
    static app_state st;
    state_init(&st);
    g_state = &st;
    CHECK(json_int(state_json(), "log") == 1, "json: %s", state_json());
    st.cfg.log = 0;
    CHECK(json_int(state_json(), "log") == 0, "log off not reported");
    CHECK(json_int(state_json(), "plat_log") == st.cfg.plateau_log, "plat_log still reported");
}

static void t_form_switches_logging(void) {
    static app_state st;
    state_init(&st);
    g_state = &st;
    capture_start();
    fc_log_set_enabled(1); /* the start: silent */
    fc_log("line-before");

    apply_form("log=0");
    CHECK(st.cfg.log == 0, "form log=0 left cfg.log=%d", st.cfg.log);
    CHECK(json_int(state_json(), "log") == 0, "panel would still read it as on");
    fc_log("line-while-off");

    apply_form("log=1");
    CHECK(st.cfg.log == 1, "form log=1 left cfg.log=%d", st.cfg.log);
    fc_log("line-after");

    const char *out = captured();
    CHECK(strstr(out, "line-before"), "nothing logged while on");
    CHECK(strstr(out, "switched off"), "no last line when switching off");
    CHECK(!strstr(out, "line-while-off"), "logged while switched off");
    CHECK(strstr(out, "switched on"), "no first line when switching on");
    CHECK(strstr(out, "line-after"), "nothing logged after switching on");

    /* the plateau's own log switch is a different key and stays separate */
    apply_form("plateau_log=0");
    CHECK(st.cfg.plateau_log == 0 && st.cfg.log == 1, "plateau_log touched log");
}

static void t_logger_starts_off(void) {
    capture_start();
    fc_log_set_enabled(0); /* the first call: silent, and then off */
    fc_log("x-hidden");
    fc_log_set_enabled(0);
    fc_log("x-hidden-2");
    fc_log_set_enabled(1);
    fc_log("x-shown");
    const char *out = captured();
    CHECK(!strstr(out, "x-hidden"), "logged while off from the start");
    CHECK(!strstr(out, "switched off"), "a line for the silent first call");
    CHECK(strstr(out, "switched on") && strstr(out, "x-shown"), "no output after turning on");
}

/* The panel and the server must use the same names for the switch. */
static void t_panel_contract(void) {
    FILE *f = fopen("web/panel.html", "r");
    CHECK(f != NULL, "web/panel.html not found (run from the repo root)");
    if (!f)
        return;
    static char html[400000];
    size_t n = fread(html, 1, sizeof html - 1, f);
    html[n] = 0;
    fclose(f);
    CHECK(strstr(html, "s.log"), "panel no longer reads the state's log field");
    CHECK(strstr(html, "'log='"), "panel no longer posts log=");
    static app_state st;
    state_init(&st);
    g_state = &st;
    CHECK(json_int(state_json(), "log") != -9999, "server does not report log");
    apply_form("log=0");
    CHECK(st.cfg.log == 0, "server ignores log=");
}

typedef struct test { const char *name; void (*fn)(void); } test;
static const test tests[] = {
    {"config file keeps the log setting", t_config_roundtrip},
    {"state JSON reports the log setting", t_state_json},
    {"the panel's form switches logging", t_form_switches_logging},
    {"logger can start switched off", t_logger_starts_off},
    {"panel and server agree on the names", t_panel_contract},
};

int main(void) {
    int bad = 0;
    for (size_t i = 0; i < sizeof tests / sizeof *tests; i++) {
        printf("[ RUN  ] %s\n", tests[i].name);
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            tests[i].fn();
            fflush(stdout);
            _exit(fails ? 1 : 0);
        }
        int st = 0;
        waitpid(pid, &st, 0);
        int ok = WIFEXITED(st) && WEXITSTATUS(st) == 0;
        printf("[ %s ] %s\n", ok ? " OK " : "FAIL", tests[i].name);
        bad += !ok;
    }
    printf("%zu tests, %d failed\n", sizeof tests / sizeof *tests, bad);
    return bad != 0;
}