/*
 * pid_rah.c  --  processor side of the MPU-6050 PID app on Vicharak Vaaman
 *
 * Shows the sensor data, tilt angles and PID actuator values (8-bit DAC
 * values) that the FPGA streams over RAH, and lets you change every PID
 * setting live from the command line.
 *
 * Build:   make            (needs librah: sudo apt install rah-service)
 * Run:     sudo ./bin/pid_rah            interactive, prints 10 lines/s
 *          sudo ./bin/pid_rah -a         print every frame (125 lines/s)
 *          sudo ./bin/pid_rah -r 2       print 2 lines/s
 *          sudo ./bin/pid_rah -k         keep the FPGA's current settings
 *                                        (default: push this program's settings at start)
 *
 * Packet format: see rtl/pid_rah_app.v (48-bit packets, big endian).
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include <unistd.h>
#include <pthread.h>
#include <time.h>

#include <rah.h>

#define APP_ID      1          /* must match `PID_APP in rah_var_defs.vh */
#define PKT         6          /* RAH packet = 48 bit */
#define MAX_CH      8

/* commands, see pid_rah_app.v */
enum { C_KP = 0x01, C_KI, C_KD, C_SP, C_SRC, C_OMIN, C_OMAX, C_ILIM, C_DOFS,
       C_EN, C_CLRI, C_STREAM = 0x10 };

static const char *src_name[] = { "accel_x", "accel_y", "accel_z", "gyro_x",
                                  "gyro_y", "gyro_z", "roll", "pitch", "temp" };
#define NSRC (int)(sizeof(src_name) / sizeof(src_name[0]))

/* settings mirror (also the values pushed at start-up) */
struct chan_cfg {
	double kp, ki, kd;     /* real gains, sent as Q16.16 */
	int    sp;             /* raw units of the source (0.01 deg for roll/pitch) */
	int    src, omin, omax, ilim, dofs, en;
};
static struct chan_cfg cfg[MAX_CH] = {
	/* same as the FPGA power-up defaults */
	{ 0.01, 0, 0, 0, 6, -127, 127, 100, 128, 1 },   /* ch0: roll   */
	{ 0.01, 0, 0, 0, 7, -127, 127, 100, 128, 1 },   /* ch1: pitch  */
	{ 0.01, 0, 0, 0, 5, -127, 127, 100, 128, 1 },   /* ch2: gyro_z */
	{ 0.01, 0, 0, 0, 6, -127, 127, 100, 128, 1 },
	{ 0.01, 0, 0, 0, 6, -127, 127, 100, 128, 1 },
	{ 0.01, 0, 0, 0, 6, -127, 127, 100, 128, 1 },
	{ 0.01, 0, 0, 0, 6, -127, 127, 100, 128, 1 },
	{ 0.01, 0, 0, 0, 6, -127, 127, 100, 128, 1 },
};
static int stream_div = 1;
static int nch_fpga = 3;               /* updated from the stream */

static volatile int print_on = 1;
static double print_hz = 10.0;          /* 0 = every frame */
static pthread_mutex_t out_lock = PTHREAD_MUTEX_INITIALIZER;

/* ------------------------------------------------------------------------- */
static int send_cmd(int op, int ch, int32_t val)
{
	char p[PKT];
	uint32_t v = (uint32_t)val;
	p[0] = (char)op;
	p[1] = (char)ch;
	p[2] = (char)(v >> 24);
	p[3] = (char)(v >> 16);
	p[4] = (char)(v >> 8);
	p[5] = (char)v;
	return rah_write(APP_ID, p, PKT);
}

static int32_t q16(double g)
{
	double v = g * 65536.0;
	if (v >  2147483647.0) v =  2147483647.0;
	if (v < -2147483648.0) v = -2147483648.0;
	return (int32_t)lround(v);
}

static void push_channel(int c)
{
	send_cmd(C_KP,   c, q16(cfg[c].kp));
	send_cmd(C_KI,   c, q16(cfg[c].ki));
	send_cmd(C_KD,   c, q16(cfg[c].kd));
	send_cmd(C_SP,   c, cfg[c].sp);
	send_cmd(C_SRC,  c, cfg[c].src);
	send_cmd(C_OMIN, c, cfg[c].omin);
	send_cmd(C_OMAX, c, cfg[c].omax);
	send_cmd(C_ILIM, c, cfg[c].ilim);
	send_cmd(C_DOFS, c, cfg[c].dofs);
	send_cmd(C_EN,   c, cfg[c].en);
	send_cmd(C_CLRI, c, 0);
}

static int is_angle(int src) { return src == 6 || src == 7; }

/* value in raw source units -> text in human units */
static void fmt_val(char *buf, size_t n, int src, int v)
{
	if (is_angle(src))
		snprintf(buf, n, "%7.2fdeg", v / 100.0);
	else
		snprintf(buf, n, "%7d", v);
}

/* ------------------------------------------------------------------------- */
static int16_t be16(const unsigned char *b) { return (int16_t)((b[0] << 8) | b[1]); }

static double now_s(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void *reader(void *arg)
{
	unsigned char p[PKT], body[(3 + MAX_CH) * PKT];
	double last = 0;
	unsigned long frames = 0, resync = 0;
	(void)arg;

	for (;;) {
		if (rah_read(APP_ID, (char *)p, PKT) < 0) {
			fprintf(stderr, "rah_read failed\n");
			sleep(1);
			continue;
		}
		if (p[0] != 0xA5) {          /* not a header: we are out of step */
			resync++;
			continue;
		}
		int nch = p[3];
		if (nch < 1 || nch > MAX_CH) { resync++; continue; }
		rah_read(APP_ID, (char *)body, (3 + nch) * PKT);

		/* channel packets must carry tags 0xC0..; otherwise resync */
		int ok = 1;
		for (int c = 0; c < nch; c++)
			if (body[(3 + c) * PKT] != (0xC0 | c)) ok = 0;
		if (!ok) { resync++; continue; }

		nch_fpga = nch;
		frames++;
		double t = now_s();
		if (!print_on || (print_hz > 0 && t - last < 1.0 / print_hz))
			continue;
		last = t;

		int stat = p[2];
		int16_t temp = be16(p + 4);
		const unsigned char *a = body, *g = body + PKT, *ang = body + 2 * PKT;
		double roll = be16(ang) / 100.0, pitch = be16(ang + 2) / 100.0;

		pthread_mutex_lock(&out_lock);
		printf("#%3u %s%s%s acc %6d %6d %6d  gyro %6d %6d %6d  T %5.1fC  roll %7.2f pitch %7.2f |",
		       p[1],
		       (stat & 1) ? "" : "[sensor not ready] ",
		       (stat & 2) ? "[I2C ERROR] " : "",
		       (stat & 4) ? "[frames dropped] " : "",
		       be16(a), be16(a + 2), be16(a + 4),
		       be16(g), be16(g + 2), be16(g + 4),
		       temp / 340.0 + 36.53, roll, pitch);
		for (int c = 0; c < nch; c++) {
			const unsigned char *q = body + (3 + c) * PKT;
			char e[24];
			fmt_val(e, sizeof e, cfg[c].src, be16(q + 4));
			printf(" ch%d %-7s u %5d DAC %3u err %s%s |", c, src_name[cfg[c].src],
			       be16(q + 2), q[1], e,
			       (c < 5 && !(stat & (8 << c))) ? " (off)" : "");
		}
		if (resync)
			printf(" resync %lu", resync);
		printf("\n");
		fflush(stdout);
		pthread_mutex_unlock(&out_lock);
	}
	return NULL;
}

/* ------------------------------------------------------------------------- */
static void show_cfg(void)
{
	printf("stream: every %d frame(s)   channels in FPGA: %d\n", stream_div, nch_fpga);
	printf("ch  source    setpoint        Kp          Ki          Kd    out_min out_max i_limit dac_ofs en\n");
	for (int c = 0; c < nch_fpga; c++) {
		char s[24];
		fmt_val(s, sizeof s, cfg[c].src, cfg[c].sp);
		printf("%2d  %-8s %s %11.5f %11.5f %11.5f %7d %7d %7d %7d %2d\n", c,
		       src_name[cfg[c].src], s, cfg[c].kp, cfg[c].ki, cfg[c].kd,
		       cfg[c].omin, cfg[c].omax, cfg[c].ilim, cfg[c].dofs, cfg[c].en);
	}
}

static void help(void)
{
	printf(
"Commands (ch = channel 0..%d, Enter on an empty line pauses/resumes the display):\n"
"  kp <ch> <gain>        proportional gain, e.g. kp 0 0.05\n"
"  ki <ch> <gain>        integral gain per sample (Ki * dt), dt = 8 ms at 125 Hz\n"
"  kd <ch> <gain>        derivative gain per sample (Kd / dt)\n"
"  sp <ch> <value>       setpoint; degrees for roll/pitch, raw counts otherwise\n"
"  src <ch> <name|0-8>   feedback: accel_x accel_y accel_z gyro_x gyro_y gyro_z roll pitch temp\n"
"  lim <ch> <min> <max>  limits of the PID output u\n"
"  ilim <ch> <n>         limit of the integral term (output units)\n"
"  ofs <ch> <n>          DAC = clamp(u + ofs, 0, 255); 128 = centred (servo/bidirectional), 0 = one-way (ESC/BLDC speed)\n"
"  on <ch> / off <ch>    enable / disable a channel (off -> DAC = ofs)\n"
"  clr <ch>              clear the integrator\n"
"  stream <N>            show every Nth frame from the FPGA (0 = stop)\n"
"  rate <hz>             lines per second on screen (0 = every frame)\n"
"  show                  print all settings\n"
"  help, quit\n", nch_fpga - 1);
}

static int parse_ch(const char *s)
{
	if (!s) return -1;
	int c = atoi(s);
	if (c < 0 || c >= nch_fpga) {
		printf("channel must be 0..%d\n", nch_fpga - 1);
		return -1;
	}
	return c;
}

static int parse_src(const char *s)
{
	if (!s) return -1;
	for (int i = 0; i < NSRC; i++)
		if (!strcasecmp(s, src_name[i])) return i;
	char *end;
	long v = strtol(s, &end, 0);
	if (*end == 0 && v >= 0 && v < NSRC) return (int)v;
	printf("unknown source '%s'\n", s);
	return -1;
}

static void command(char *line)
{
	char *w[5] = { 0 };
	int n = 0;
	for (char *t = strtok(line, " \t\r\n"); t && n < 5; t = strtok(NULL, " \t\r\n"))
		w[n++] = t;

	pthread_mutex_lock(&out_lock);
	if (n == 0) {
		print_on = !print_on;
		printf(print_on ? "display resumed\n" : "display paused (Enter to resume)\n");
		goto out;
	}
	int c;
	if (!strcmp(w[0], "help") || !strcmp(w[0], "?")) help();
	else if (!strcmp(w[0], "show")) show_cfg();
	else if (!strcmp(w[0], "quit") || !strcmp(w[0], "q")) exit(0);
	else if (!strcmp(w[0], "stream") && w[1]) {
		stream_div = atoi(w[1]);
		send_cmd(C_STREAM, 0, stream_div);
	} else if (!strcmp(w[0], "rate") && w[1]) {
		print_hz = atof(w[1]);
	} else if ((!strcmp(w[0], "kp") || !strcmp(w[0], "ki") || !strcmp(w[0], "kd")) &&
		   w[2] && (c = parse_ch(w[1])) >= 0) {
		double g = atof(w[2]);
		int op = w[0][1] == 'p' ? C_KP : w[0][1] == 'i' ? C_KI : C_KD;
		if (op == C_KP) cfg[c].kp = g; else if (op == C_KI) cfg[c].ki = g; else cfg[c].kd = g;
		send_cmd(op, c, q16(g));
		if (q16(g) == 0 && g != 0)
			printf("note: %g is below the gain resolution (1/65536)\n", g);
	} else if (!strcmp(w[0], "sp") && w[2] && (c = parse_ch(w[1])) >= 0) {
		double v = atof(w[2]);
		cfg[c].sp = (int)lround(is_angle(cfg[c].src) ? v * 100.0 : v);
		send_cmd(C_SP, c, cfg[c].sp);
	} else if (!strcmp(w[0], "src") && w[2] && (c = parse_ch(w[1])) >= 0) {
		int s = parse_src(w[2]);
		if (s >= 0) {
			cfg[c].src = s;
			send_cmd(C_SRC, c, s);
			send_cmd(C_CLRI, c, 0);
			printf("ch%d now follows %s; setpoint is still %d raw (use sp to change)\n",
			       c, src_name[s], cfg[c].sp);
		}
	} else if (!strcmp(w[0], "lim") && w[3] && (c = parse_ch(w[1])) >= 0) {
		cfg[c].omin = atoi(w[2]);
		cfg[c].omax = atoi(w[3]);
		send_cmd(C_OMIN, c, cfg[c].omin);
		send_cmd(C_OMAX, c, cfg[c].omax);
	} else if (!strcmp(w[0], "ilim") && w[2] && (c = parse_ch(w[1])) >= 0) {
		cfg[c].ilim = atoi(w[2]);
		send_cmd(C_ILIM, c, cfg[c].ilim);
	} else if (!strcmp(w[0], "ofs") && w[2] && (c = parse_ch(w[1])) >= 0) {
		cfg[c].dofs = atoi(w[2]);
		send_cmd(C_DOFS, c, cfg[c].dofs);
	} else if ((!strcmp(w[0], "on") || !strcmp(w[0], "off")) && (c = parse_ch(w[1])) >= 0) {
		cfg[c].en = !strcmp(w[0], "on");
		send_cmd(C_EN, c, cfg[c].en);
	} else if (!strcmp(w[0], "clr") && (c = parse_ch(w[1])) >= 0) {
		send_cmd(C_CLRI, c, 0);
	} else {
		printf("? (type help)\n");
	}
out:
	pthread_mutex_unlock(&out_lock);
}

int main(int argc, char *argv[])
{
	int keep = 0, opt;
	while ((opt = getopt(argc, argv, "ar:kh")) != -1) {
		switch (opt) {
		case 'a': print_hz = 0; break;
		case 'r': print_hz = atof(optarg); break;
		case 'k': keep = 1; break;
		default:
			printf("usage: sudo %s [-a] [-r lines_per_s] [-k]\n", argv[0]);
			return 1;
		}
	}

	int v = rah_check_version_compatible();
	if (v < 0) { fprintf(stderr, "run as root (sudo)\n"); return 1; }
	if (v == 0) fprintf(stderr, "warning: FPGA RAH design and rah-service versions do not match\n");

	rah_clear_buffer(APP_ID);
	if (!keep) {
		send_cmd(C_STREAM, 0, 0);               /* quiet while configuring */
		for (int c = 0; c < nch_fpga; c++)
			push_channel(c);
	}
	send_cmd(C_STREAM, 0, stream_div);
	rah_clear_buffer(APP_ID);

	pthread_t tid;
	pthread_create(&tid, NULL, reader, NULL);

	help();
	char line[256];
	while (fgets(line, sizeof line, stdin))
		command(line);

	send_cmd(C_STREAM, 0, 0);
	return 0;
}
