/*
 * MoorGuardCore.c  ——  MoorGuard-FPSO 32位核心算法动态链接库 (供 LabVIEW 2024 32位调用)
 * 编译命令 (32位 MinGW GCC):
 *   gcc -std=gnu99 -O2 -shared -static-libgcc MoorGuardCore.c -o MoorGuardCore.dll -lm
 *
 * 导出 6 个标准 __cdecl 函数 (LabVIEW 调用库函数节点选 "C" 调用规范):
 *   1. MG_Reset
 *   2. MG_Step
 *   3. MG_Control
 *   4. MG_GetDiagnosis
 *   5. MG_GetVisuals
 *   6. MG_ExportStorage
 */
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

#define EXPORT __declspec(dllexport)

#define PI_VAL 3.14159265358979323846
#define FS     100.0
#define NBLK   20        /* 每次推进 0.2 s (20 点) */
#define WIN    2048      /* FFT 与雨流滑窗长度 (20.48 s) */
#define NPS    120       /* 频谱/瀑布图频点数 (0 ~ 5.81 Hz, df = 0.0488 Hz) */
#define WF_ROW 30        /* 瀑布图时间深度 (最近 30 秒) */
#define TRAJ_N 150       /* 俯视漂移轨迹点数 (最近 30 秒) */
#define CAT_NP 30        /* 每根悬链线离散点数 */
#define WAVE_N 60        /* 波浪面离散点数 */
#define MAX_AL 30        /* 告警黑匣子保留最近 30 条 */

/* 物理常数 (与前期验证一致) */
static const double DEP  = 300.0;
static const double WSUB = 1.5;
static const double H0   = 1500.0;
static const double KST  = 60.0;
static const double MU   = 170.0;
static const double LV   = 40.0;
static const double MBL  = 12000.0;
static const double T0_N = 1950.0;
static const double KTH  = 5.0;
static const double RTH  = 0.08;
static const double A_AR = 2.0 * PI_VAL * 0.12 * 0.12 / 4.0;
static const double AD_SN = 6.0e10;
static const double M_SN  = 3.0;
static const double RF_GATE = 5.0;
static const double RF_BINW = 20.0;

/* 诊断文案 (UTF-8) */
static const char *DIAG_UTF8[7] = {
    "健康运行",
    "倾角传感器漂移(防误报)",
    "刚度/腐蚀退化预警",
    "瞬态断丝冲击告警",
    "松弛/Snap冲击告警",
    "ULS张力超限危险",
    "断缆失效紧急报警"
};

/* 全局引擎状态 (单实例，简化 LabVIEW 连线) */
typedef struct {
    int inited;
    unsigned long long rng_state;
    double t;
    double tc;
    int last_cond;
    double st[16];

    /* 2048 点循环滑窗 */
    double buf_ang[4][WIN];
    double buf_acc[4][WIN];
    double buf_TA[4][WIN];
    int blk_cnt;
    int rf_blks;

    /* 当前海况记录 */
    double cur_Hs, cur_Tp, cur_Uc;
    double xo, yo, temp;

    /* 诊断与特征输出 */
    double TA[4], TB[4], TA0[4], TB0[4];
    double f1[4], Kt[4], HI[4];
    int code[4], prev_code[4];
    double HIall;
    int worst;

    /* 疲劳统计 */
    double Dacc[4];
    double rf_hist[20];
    double Smax_L1;
    double nc_L1;
    double life_yr;
    double rf_time_s;

    /* 频谱 / 瀑布图 / 轨迹 */
    double fft_spec[NPS];
    double waterfall[WF_ROW * NPS];
    double traj_x[TRAJ_N];
    double traj_y[TRAJ_N];
    int traj_cnt;

    /* 告警黑匣子 (UTF-8) */
    char alarm_ts[MAX_AL][32];
    char alarm_txt[MAX_AL][160];
    int alarm_cnt;
    char latest_alarm_utf8[192];

    /* CSV 头标志 */
    char last_csv_path[512];
} EngineState;

static EngineState G;

static double next_rand(void) {
    G.rng_state = G.rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
    return (double)((G.rng_state >> 11) & ((1ULL << 53) - 1)) / 9007199254740992.0;
}

static void utf8_to_ansi(const char *utf8, char *out, int out_len) {
    if (!out || out_len <= 0) return;
    out[0] = '\0';
    if (!utf8 || !utf8[0]) return;
    wchar_t wbuf[512];
    int wn = MultiByteToWideChar(CP_UTF8, 0, utf8, -1, wbuf, 512);
    if (wn > 0) {
        WideCharToMultiByte(CP_ACP, 0, wbuf, -1, out, out_len, NULL, NULL);
        out[out_len - 1] = '\0';
    }
}

static void now_str(char *buf, int len) {
    time_t tt = time(NULL);
    struct tm *lt = localtime(&tt);
    if (lt) {
        snprintf(buf, len, "%04d-%02d-%02d %02d:%02d:%02d",
                 lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday,
                 lt->tm_hour, lt->tm_min, lt->tm_sec);
    } else {
        snprintf(buf, len, "2026-11-24 00:00:00");
    }
}

static void push_alarm(const char *msg_utf8) {
    char ts[32];
    now_str(ts, sizeof(ts));
    if (G.alarm_cnt < MAX_AL) {
        strncpy(G.alarm_ts[G.alarm_cnt], ts, 31);
        strncpy(G.alarm_txt[G.alarm_cnt], msg_utf8, 159);
        G.alarm_cnt++;
    } else {
        memmove(G.alarm_ts[0], G.alarm_ts[1], (MAX_AL - 1) * sizeof(G.alarm_ts[0]));
        memmove(G.alarm_txt[0], G.alarm_txt[1], (MAX_AL - 1) * sizeof(G.alarm_txt[0]));
        strncpy(G.alarm_ts[MAX_AL - 1], ts, 31);
        strncpy(G.alarm_txt[MAX_AL - 1], msg_utf8, 159);
    }
    snprintf(G.latest_alarm_utf8, sizeof(G.latest_alarm_utf8), "[%s] %s", ts + 11, msg_utf8);
}

/* 4阶巴特沃斯高通滤波 (用于提取断丝高频冲击) */
static void butter_hp4(const double *x, double *y, int n, double fs, double fc) {
    const double Qs[2] = {0.54119610, 1.30656296};
    double tmp[1024];
    if (n > 1024) n = 1024;
    memcpy(tmp, x, sizeof(double) * n);
    for (int s = 0; s < 2; s++) {
        double w0 = 2.0 * PI_VAL * fc / fs;
        double al = sin(w0) / (2.0 * Qs[s]);
        double c = cos(w0);
        double b0 = (1.0 + c) * 0.5, b1 = -(1.0 + c), b2 = (1.0 + c) * 0.5;
        double a0 = 1.0 + al, a1 = -2.0 * c, a2 = 1.0 - al;
        double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
        for (int i = 0; i < n; i++) {
            double xi = tmp[i];
            double yi = (b0 * xi + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2) / a0;
            x2 = x1; x1 = xi; y2 = y1; y1 = yi;
            tmp[i] = yi;
        }
    }
    memcpy(y, tmp, sizeof(double) * n);
}

/* 汉宁窗 + 2048点 基2 FFT (速度极快, <0.2 ms) */
static void fft_power_2048(const double *x, double *P_out, int n_bins) {
    static double re[WIN], im[WIN];
    double m = 0.0;
    for (int i = 0; i < WIN; i++) m += x[i];
    m /= WIN;
    for (int i = 0; i < WIN; i++) {
        double w = 0.5 * (1.0 - cos(2.0 * PI_VAL * i / WIN));
        re[i] = (x[i] - m) * w;
        im[i] = 0.0;
    }
    /* 位反转置换 */
    for (int i = 1, j = 0; i < WIN; i++) {
        int bit = WIN >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            double tr = re[i]; re[i] = re[j]; re[j] = tr;
        }
    }
    /* 蝶形计算 */
    for (int len = 2; len <= WIN; len <<= 1) {
        double ang = -2.0 * PI_VAL / len;
        double wlen_r = cos(ang), wlen_i = sin(ang);
        for (int i = 0; i < WIN; i += len) {
            double wr = 1.0, wi = 0.0;
            for (int j = 0; j < len / 2; j++) {
                int u = i + j, v = i + j + len / 2;
                double vr = re[v] * wr - im[v] * wi;
                double vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr; im[v] = im[u] - vi;
                re[u] += vr;        im[u] += vi;
                double nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
    double scale = (double)WIN * (double)WIN;
    for (int k = 0; k < n_bins; k++) {
        P_out[k] = (re[k] * re[k] + im[k] * im[k]) / scale;
    }
}

static void peak_freq_tension(const double *P, int n, double df, double *fpk_o, double *TB_o) {
    int i0 = (int)floor(0.5 / df);
    int i1 = (int)floor(5.0 / df);
    if (i0 < 1) i0 = 1;
    if (i1 > n - 2) i1 = n - 2;
    int ib = i0;
    double best = P[i0];
    for (int i = i0; i <= i1; i++) {
        if (P[i] > best) { best = P[i]; ib = i; }
    }
    double ya = log(P[ib - 1] + 1e-20);
    double yb = log(P[ib] + 1e-20);
    double yc = log(P[ib + 1] + 1e-20);
    double d = 0.0;
    if ((ya - 2.0 * yb + yc) < 0.0) d = 0.5 * (ya - yc) / (ya - 2.0 * yb + yc);
    double fpk = (ib + d) * df;
    *fpk_o = fpk;
    *TB_o = 4.0 * MU * LV * LV * fpk * fpk / 1000.0;
}

static double calc_kurtosis(const double *x, int n) {
    double m = 0.0;
    for (int i = 0; i < n; i++) m += x[i];
    m /= n;
    double m2 = 0.0, m4 = 0.0;
    for (int i = 0; i < n; i++) {
        double d = x[i] - m;
        double d2 = d * d;
        m2 += d2;
        m4 += d2 * d2;
    }
    m2 /= n; m4 /= n;
    return (m2 > 1e-12) ? (m4 / (m2 * m2)) : 3.0;
}

static void calc_rainflow(const double *x, int n, double *hist20, double *D_out, double *Smax_out, double *nc_out) {
    static double r[WIN + 16], sk[WIN + 16], rng[WIN + 16], cnt[WIN + 16];
    int nr = 0, ic = 0;
    double dir = 0.0;
    if (n > 0) { r[0] = x[0]; nr = 1; }
    for (int i = 1; i < n; i++) {
        double d = x[i] - r[nr - 1];
        if (nr == 1) {
            if (fabs(d) > RF_GATE) { r[1] = x[i]; nr = 2; dir = d; }
        } else {
            if (d * dir > 0.0) {
                r[nr - 1] = x[i];
            } else if (fabs(d) > RF_GATE) {
                r[nr] = x[i]; nr++; dir = d;
            }
        }
    }
    int sp = 0;
    for (int i = 0; i < nr; i++) {
        sk[sp++] = r[i];
        while (sp >= 3) {
            double X = fabs(sk[sp - 1] - sk[sp - 2]);
            double Y = fabs(sk[sp - 2] - sk[sp - 3]);
            if (X >= Y) {
                if (sp == 3) {
                    rng[ic] = Y; cnt[ic] = 0.5; ic++;
                    sk[0] = sk[1]; sk[1] = sk[2]; sp = 2;
                } else {
                    rng[ic] = Y; cnt[ic] = 1.0; ic++;
                    sk[sp - 3] = sk[sp - 1]; sp -= 2;
                }
            } else break;
        }
    }
    for (int i = 0; i < sp - 1; i++) {
        rng[ic] = fabs(sk[i + 1] - sk[i]); cnt[ic] = 0.5; ic++;
    }
    if (hist20) memset(hist20, 0, sizeof(double) * 20);
    double Dd = 0.0, Sm = 0.0;
    for (int i = 0; i < ic; i++) {
        double S = rng[i] * 1000.0 / A_AR / 1.0e6;
        if (S > Sm) Sm = S;
        Dd += cnt[i] * pow(S, M_SN) / AD_SN;
        if (hist20) {
            int b = (int)floor(rng[i] / RF_BINW);
            if (b > 19) b = 19;
            if (b < 0) b = 0;
            hist20[b] += cnt[i];
        }
    }
    *D_out = Dd;
    if (Smax_out) *Smax_out = Sm;
    if (nc_out) *nc_out = (double)ic;
}

/* ==================== 导出函数 1: 复位初始化 ==================== */
EXPORT int __cdecl MG_Reset(void) {
    memset(&G, 0, sizeof(G));
    G.inited = 1;
    G.rng_state = 12345ULL;
    G.cur_Hs = 3.0; G.cur_Tp = 10.0; G.cur_Uc = 0.8;
    G.temp = 18.0;
    G.HIall = 100.0;
    G.life_yr = 120.0;
    for (int i = 0; i < 4; i++) {
        G.TA[i] = T0_N; G.TB[i] = T0_N;
        G.f1[i] = 1.35; G.Kt[i] = 3.0; G.HI[i] = 100.0;
        for (int k = 0; k < WIN; k++) {
            G.buf_TA[i][k] = T0_N;
            G.buf_ang[i][k] = 68.0;
        }
    }
    push_alarm("系统初始化完成，四缆运行正常");
    return 0;
}

/* ==================== 导出函数 2: 推进 0.2s 仿真与实时解算 ==================== */
EXPORT int __cdecl MG_Step(
    double Hs, double Tp, double Uc, int cond, double sev, int tgt, double noise,
    double *t_out, double *xo_out, double *yo_out, double *temp_out,
    double *TA_cur4, double *acc_raw20, double *acc_hp20)
{
    if (!G.inited) MG_Reset();
    if (Hs < 0.5) Hs = 0.5;
    if (Tp < 4.0) Tp = 4.0;
    if (tgt < 0 || tgt > 3) tgt = 0;
    if (cond < 0 || cond > 5) cond = 0;
    if (cond != G.last_cond) {
        G.tc = G.t;
        G.last_cond = cond;
    }
    G.cur_Hs = Hs; G.cur_Tp = Tp; G.cur_Uc = Uc;

    const double ux[4] = {0.7071, 0.7071, -0.7071, -0.7071};
    const double uy[4] = {0.7071, -0.7071, 0.7071, -0.7071};
    const double Hsl = 0.25 * H0;
    const double dt = 1.0 / FS;
    const double wp = 2.0 * PI_VAL / Tp;
    const double dw = 1.4 * wp / 7.0;
    double Tr = 1.0;
    if (cond == 1) Tr = 12.0;
    if (cond == 2) Tr = 15.0;
    if (cond == 3) Tr = 15.0;
    if (cond == 5) Tr = 3.0;

    double ang_blk[4][NBLK], acc_blk[4][NBLK], TA_blk[4][NBLK];
    double dx = 0.0, dy = 0.0;

    for (int j = 0; j < NBLK; j++) {
        double t = G.t + j * dt;
        double rmp = (cond == 0) ? 0.0 : (t - G.tc) / Tr;
        if (rmp < 0.0) rmp = 0.0;
        if (rmp > 1.0) rmp = 1.0;
        double Hse = (cond == 1) ? (Hs + 8.0 * sev * rmp) : Hs;

        double xw = 0.0, yw = 0.0, aw = 0.0;
        for (int q = 0; q < 8; q++) {
            double wk = 0.6 * wp + q * dw;
            double Sk = 0.3125 * Hse * Hse * pow(wp, 4.0) * pow(wk, -5.0) * exp(-1.25 * pow(wp / wk, 4.0));
            double ak = sqrt(2.0 * Sk * dw);
            xw += ak * sin(wk * t + 2.39996 * q + 0.5);
            yw += 0.35 * ak * sin(wk * t + 4.0799 * q + 1.3);
            aw -= ak * wk * wk * sin(wk * t + 2.39996 * q + 0.5);
        }

        double slf = 0.15 * Hse * Hse * sin(2.0 * PI_VAL * t / 110.0 + 1.1);
        double Fx = -2.0 * KST * (0.5 * Hse + 6.0 * Uc * Uc + slf);
        double Fy = -0.2 * KST * Hse * sin(2.0 * PI_VAL * t / 170.0);
        double Kxx = 0, Kxy = 0, Kyy = 0, Bx = Fx, By = Fy;
        for (int i = 0; i < 4; i++) {
            double ew = (cond == 5 && i == tgt) ? (1.0 - rmp) : 1.0;
            Kxx += ew * KST * ux[i] * ux[i];
            Kxy += ew * KST * ux[i] * uy[i];
            Kyy += ew * KST * uy[i] * uy[i];
            Bx += ew * H0 * ux[i];
            By += ew * H0 * uy[i];
        }
        double det = Kxx * Kyy - Kxy * Kxy;
        dx = (Kyy * Bx - Kxy * By) / det - xw;
        dy = (Kxx * By - Kxy * Bx) / det + yw;

        for (int i = 0; i < 4; i++) {
            double ew = (cond == 5 && i == tgt) ? (1.0 - rmp) : 1.0;
            double Hh = H0 - KST * (dx * ux[i] + dy * uy[i]);
            if (Hh < Hsl) {
                Hh = Hsl;
                G.st[i] = 1.0;
            } else if (G.st[i] > 0.5) {
                G.st[i] = 0.0;
                G.st[4 + i] = t;
            }
            double tau = t - G.st[4 + i];
            if (G.st[4 + i] > 0.0 && tau < 3.0) Hh += 0.5 * H0 * exp(-tau / 0.4);
            Hh *= ew;

            double s = sqrt(DEP * DEP + 2.0 * DEP * Hh / WSUB);
            double th = atan2(WSUB * s, Hh) * 180.0 / PI_VAL;
            double Tt = Hh + WSUB * DEP;

            double u1 = next_rand();
            if (u1 < 1e-9) u1 = 1e-9;
            double u2 = next_rand();
            double g1 = sqrt(-2.0 * log(u1)) * cos(2.0 * PI_VAL * u2);
            double g2 = sqrt(-2.0 * log(u1)) * sin(2.0 * PI_VAL * u2);

            if (cond == 3 && i == tgt) th += 5.0 * sev * rmp;
            ang_blk[i][j] = th + 0.1 * noise * g1;

            /* 悬链线倾角法反演 TA */
            double thr = ang_blk[i][j] * PI_VAL / 180.0;
            if (thr > 1.5533) thr = 1.5533;
            if (thr < 0.05) thr = 0.05;
            double tn = tan(thr), sc = 1.0 / cos(thr);
            TA_blk[i][j] = WSUB * DEP * (1.0 + sc) / (tn * tn) + WSUB * DEP;

            /* 振动加速度 + 故障注入 */
            double f1 = sqrt(Tt * 1000.0 / MU) / (2.0 * LV);
            if (cond == 2 && i == tgt) f1 *= (1.0 - 0.2 * sev * rmp);
            G.st[8 + i] += 2.0 * PI_VAL * f1 * dt;
            if (G.st[8 + i] > 6283.1853) G.st[8 + i] -= 6283.1853;
            double Av = (0.25 + 0.6 * Uc) * (1.0 + 0.3 * sin(2.0 * PI_VAL * t / 17.0 + i)) * (0.3 + 0.7 * ew);
            double a = Av * sin(G.st[8 + i]) + 0.25 * Av * sin(2.0 * G.st[8 + i] + 0.7)
                       + 0.3 * aw * ux[i] + 0.3 * noise * g2;
            if (G.st[4 + i] > 0.0 && tau < 1.0) a += 10.0 * exp(-tau / 0.08) * sin(2.0 * PI_VAL * 18.0 * tau);
            if (cond == 4 && i == tgt) {
                double kb = floor(t / 3.0);
                double rr = sin(kb * 12.9898) * 43758.5453;
                rr -= floor(rr);
                double tk = 3.0 * kb + 2.4 * rr;
                double tb = t - tk;
                if (tb >= 0.0 && tb < 0.6 && tk > G.tc) {
                    a += 6.0 * sev * (0.6 + 0.4 * rr) * exp(-tb / 0.05) * sin(2.0 * PI_VAL * 23.0 * tb);
                }
            }
            acc_blk[i][j] = a;
        }
    }

    G.t += NBLK * dt;
    G.xo = dx;
    G.yo = dy;
    G.temp = 18.0 + 1.5 * sin(2.0 * PI_VAL * G.t / 600.0);
    G.blk_cnt++;

    /* 更新 2048 滑窗 */
    for (int i = 0; i < 4; i++) {
        memmove(&G.buf_ang[i][0], &G.buf_ang[i][NBLK], sizeof(double) * (WIN - NBLK));
        memmove(&G.buf_acc[i][0], &G.buf_acc[i][NBLK], sizeof(double) * (WIN - NBLK));
        memmove(&G.buf_TA[i][0],  &G.buf_TA[i][NBLK],  sizeof(double) * (WIN - NBLK));
        memcpy(&G.buf_ang[i][WIN - NBLK], ang_blk[i], sizeof(double) * NBLK);
        memcpy(&G.buf_acc[i][WIN - NBLK], acc_blk[i], sizeof(double) * NBLK);
        memcpy(&G.buf_TA[i][WIN - NBLK],  TA_blk[i],  sizeof(double) * NBLK);
    }

    /* 更新漂移轨迹 (150 点) */
    if (G.traj_cnt < TRAJ_N) {
        G.traj_x[G.traj_cnt] = dx;
        G.traj_y[G.traj_cnt] = dy;
        G.traj_cnt++;
    } else {
        memmove(&G.traj_x[0], &G.traj_x[1], sizeof(double) * (TRAJ_N - 1));
        memmove(&G.traj_y[0], &G.traj_y[1], sizeof(double) * (TRAJ_N - 1));
        G.traj_x[TRAJ_N - 1] = dx;
        G.traj_y[TRAJ_N - 1] = dy;
    }

    /* 输出本块张力均值 (4缆) 和 L1 原始/高通加速度 (20点) */
    if (TA_cur4) {
        for (int i = 0; i < 4; i++) {
            double sm = 0.0;
            for (int j = 0; j < NBLK; j++) sm += TA_blk[i][j];
            TA_cur4[i] = sm / NBLK;
        }
    }
    double hp_tmp[1024];
    butter_hp4(&G.buf_acc[0][WIN - 1024], hp_tmp, 1024, FS, 8.0);
    if (acc_raw20) memcpy(acc_raw20, acc_blk[0], sizeof(double) * NBLK);
    if (acc_hp20)  memcpy(acc_hp20, &hp_tmp[1024 - NBLK], sizeof(double) * NBLK);

    /* 每 1.0 秒 (5 块) 更新频谱、瀑布图、峭度、诊断 */
    if (G.blk_cnt % 5 == 0) {
        double Tmin[4], Tmax[4], angm[4];
        for (int i = 0; i < 4; i++) {
            double sTA = 0.0; Tmin[i] = 1e9; Tmax[i] = -1e9;
            for (int k = 0; k < WIN; k++) {
                double v = G.buf_TA[i][k];
                sTA += v;
                if (v < Tmin[i]) Tmin[i] = v;
                if (v > Tmax[i]) Tmax[i] = v;
            }
            G.TA[i] = sTA / WIN;
            double a1 = 0.0;
            for (int k = WIN - 100; k < WIN; k++) a1 += G.buf_ang[i][k];
            angm[i] = a1 / 100.0;

            double P[NPS];
            fft_power_2048(G.buf_acc[i], P, NPS);
            if (i == 0) {
                memcpy(G.fft_spec, P, sizeof(double) * NPS);
                /* 瀑布图向上滚动 1 行 */
                memmove(&G.waterfall[0], &G.waterfall[NPS], sizeof(double) * (WF_ROW - 1) * NPS);
                for (int k = 0; k < NPS; k++) {
                    double dB = 10.0 * log10(P[k] + 1e-10);
                    G.waterfall[(WF_ROW - 1) * NPS + k] = (dB < -70.0) ? -70.0 : dB;
                }
            }
            if (G.blk_cnt >= 100) {
                peak_freq_tension(P, NPS, FS / WIN, &G.f1[i], &G.TB[i]);
            } else {
                G.TB[i] = G.TA[i];
            }

            double seg[1024], hp[1024];
            double m = 0.0;
            for (int k = 0; k < 1024; k++) { seg[k] = G.buf_acc[i][WIN - 1024 + k]; m += seg[k]; }
            m /= 1024.0;
            for (int k = 0; k < 1024; k++) seg[k] -= m;
            butter_hp4(seg, hp, 1024, FS, 8.0);
            G.Kt[i] = (G.blk_cnt >= 50) ? calc_kurtosis(&hp[512], 512) : 3.0;
        }

        /* 第 25 秒自动完成一次基线标定 (若用户尚未手动标定) */
        if (G.blk_cnt == 125 && G.TA0[0] < 1.0) {
            for (int i = 0; i < 4; i++) { G.TA0[i] = G.TA[i]; G.TB0[i] = G.TB[i]; }
            push_alarm("已完成自动基线标定，双法一致性校核已激活");
        }

        /* 四维融合诊断 */
        double mn = 101.0, sm = 0.0;
        int wi = 0;
        for (int i = 0; i < 4; i++) {
            int cd = 0;
            double dA = 0.0, dB = 0.0, dev = 0.0;
            if (G.TA0[i] > 1.0 && G.TB0[i] > 1.0) {
                dA = G.TA[i] / G.TA0[i] - 1.0;
                dB = G.TB[i] / G.TB0[i] - 1.0;
                dev = fabs(dA - dB);
            }
            double u = Tmax[i] / MBL;
            double hi = 100.0 - 60.0 * fmax(0.0, u - 0.2);
            if (dev > RTH) {
                if (fabs(dB) > fabs(dA)) {
                    cd = 2;
                    hi = fmin(85.0, fmax(40.0, 100.0 - 150.0 * dev));
                } else {
                    cd = 1;
                    hi = 80.0;
                }
            }
            if (Tmax[i] > MBL / 1.67) { cd = 5; hi = 30.0; }
            if (G.Kt[i] > KTH)        { cd = 3; hi = 50.0; }
            if (Tmin[i] < 0.5 * T0_N) { cd = 4; hi = 40.0; }
            if (angm[i] > 85.0)       { cd = 6; hi = 0.0;  }

            G.code[i] = cd;
            G.HI[i] = hi;
            if (hi < mn) { mn = hi; wi = i + 1; }
            sm += hi;

            if (cd != G.prev_code[i]) {
                char msg[160];
                snprintf(msg, sizeof(msg), "L%d 状态变化 -> %s (TA=%.0fkN, TB=%.0fkN, K=%.1f)",
                         i + 1, DIAG_UTF8[cd], G.TA[i], G.TB[i], G.Kt[i]);
                push_alarm(msg);
                G.prev_code[i] = cd;
            }
        }
        G.HIall = 0.6 * mn + 0.4 * (sm / 4.0);
        G.worst = (mn < 90.0) ? wi : 0;
    }

    /* 每 5 秒 (25 块) 滚动更新雨流直方图; 每 20.4 秒 (102 块) 累加一次完整窗口疲劳损伤 */
    if (G.blk_cnt >= 102 && (G.blk_cnt % 25 == 0)) {
        double D_tmp = 0.0;
        calc_rainflow(G.buf_TA[0], WIN, G.rf_hist, &D_tmp, &G.Smax_L1, &G.nc_L1);
        if (G.blk_cnt - G.rf_blks >= 102) {
            for (int i = 0; i < 4; i++) {
                double Di = 0.0;
                calc_rainflow(G.buf_TA[i], WIN, (i == 0 ? G.rf_hist : NULL), &Di,
                              (i == 0 ? &G.Smax_L1 : NULL), (i == 0 ? &G.nc_L1 : NULL));
                G.Dacc[i] += Di;
            }
            G.rf_time_s += 102 * NBLK * dt;
            G.rf_blks = G.blk_cnt;
        }
        double eff_rate = (G.rf_time_s > 1.0 && G.Dacc[0] > 0.0)
                          ? (G.Dacc[0] / G.rf_time_s * 31557600.0)
                          : (D_tmp / (WIN * dt) * 31557600.0);
        G.life_yr = (eff_rate > 1e-6) ? fmin(200.0, 1.0 / eff_rate) : 200.0;
    }

    if (t_out) *t_out = G.t;
    if (xo_out) *xo_out = G.xo;
    if (yo_out) *yo_out = G.yo;
    if (temp_out) *temp_out = G.temp;
    return 0;
}

/* ==================== 导出函数 3: 基线标定 / 复位疲劳 ==================== */
/* action: 0 = 锁定当前基线, 1 = 清零疲劳损伤 */
EXPORT int __cdecl MG_Control(int action) {
    if (!G.inited) MG_Reset();
    if (action == 0) {
        for (int i = 0; i < 4; i++) {
            G.TA0[i] = G.TA[i];
            G.TB0[i] = G.TB[i];
        }
        push_alarm("手动基线标定完成，已更新四缆参考张力");
    } else if (action == 1) {
        for (int i = 0; i < 4; i++) G.Dacc[i] = 0.0;
        G.rf_time_s = 0.0;
        G.rf_blks = G.blk_cnt;
        G.life_yr = 120.0;
        push_alarm("已清零累积疲劳损伤，重新开始雨流统计");
    }
    return 0;
}

/* ==================== 导出函数 4: 读取诊断与疲劳全套指标 ==================== */
EXPORT int __cdecl MG_GetDiagnosis(
    double *TA4, double *TB4, double *f1_4, double *Kt4, double *HI4, int *code4,
    double *HIall, int *worst, double *Dacc_L1, double *Smax_L1, double *life_yr, double *nc_L1,
    double *rf_hist20, char *alarm_msg, int msg_len)
{
    if (!G.inited) MG_Reset();
    if (TA4)   memcpy(TA4,   G.TA,   sizeof(double) * 4);
    if (TB4)   memcpy(TB4,   G.TB,   sizeof(double) * 4);
    if (f1_4)  memcpy(f1_4,  G.f1,   sizeof(double) * 4);
    if (Kt4)   memcpy(Kt4,   G.Kt,   sizeof(double) * 4);
    if (HI4)   memcpy(HI4,   G.HI,   sizeof(double) * 4);
    if (code4) memcpy(code4, G.code, sizeof(int) * 4);
    if (HIall) *HIall = G.HIall;
    if (worst) *worst = G.worst;
    if (Dacc_L1) *Dacc_L1 = G.Dacc[0];
    if (Smax_L1) *Smax_L1 = G.Smax_L1;
    if (life_yr) *life_yr = G.life_yr;
    if (nc_L1)   *nc_L1   = G.nc_L1;
    if (rf_hist20) memcpy(rf_hist20, G.rf_hist, sizeof(double) * 20);
    if (alarm_msg && msg_len > 0) utf8_to_ansi(G.latest_alarm_utf8, alarm_msg, msg_len);
    return 0;
}

/* ==================== 导出函数 5: 读取频谱/瀑布图/数字孪生 XY 坐标 ==================== */
/*
 * fft_spec120     : 120点功率谱 (dB, 0~5.8Hz)
 * waterfall3600   : 30x120 扁平数组 (dB), 在 LabVIEW 里用 Reshape(30, 120) 接强度图
 * wave_x60/y60    : 海面动态波浪坐标 (X: -650..650 m, Y: 水面上下波动 m)
 * cat_x120/y120   : 4根悬链线坐标 (每根30点: 0..29=L1, 30..59=L2, 60..89=L3, 90..119=L4; Y: 0..-300 m)
 * traj_x150/y150  : 平台漂移历史轨迹 (最近150点, 单位 m)
 */
EXPORT int __cdecl MG_GetVisuals(
    double *fft_spec120, double *waterfall3600,
    double *wave_x60, double *wave_y60,
    double *cat_x120, double *cat_y120,
    double *traj_x150, double *traj_y150)
{
    if (!G.inited) MG_Reset();
    if (fft_spec120) {
        for (int k = 0; k < NPS; k++) {
            double dB = 10.0 * log10(G.fft_spec[k] + 1e-10);
            fft_spec120[k] = (dB < -70.0) ? -70.0 : dB;
        }
    }
    if (waterfall3600) memcpy(waterfall3600, G.waterfall, sizeof(double) * WF_ROW * NPS);

    if (wave_x60 && wave_y60) {
        for (int k = 0; k < WAVE_N; k++) {
            double x = -950.0 + 1900.0 * k / (WAVE_N - 1.0);
            wave_x60[k] = x;
            wave_y60[k] = 3.0 * G.cur_Hs * sin(0.018 * x - 1.8 * G.t);
        }
    }

    if (cat_x120 && cat_y120) {
        /* 侧视投影: L1/L2 向右(+1), L3/L4 向左(-1), 略微错开导缆孔X以区分4根线 */
        const double sides[4] = {1.0, 1.0, -1.0, -1.0};
        const double xfair[4] = {55.0, 35.0, -55.0, -35.0};
        for (int i = 0; i < 4; i++) {
            double Hh = G.TA[i] - WSUB * DEP;
            int base = i * CAT_NP;
            if (Hh < 50.0 || G.code[i] == 6) {
                for (int k = 0; k < CAT_NP; k++) {
                    double frac = (double)k / (CAT_NP - 1.0);
                    cat_x120[base + k] = G.xo + xfair[i] + sides[i] * 18.0 * sin(PI_VAL * frac);
                    cat_y120[base + k] = -DEP * frac;
                }
            } else {
                double a = Hh / WSUB;
                double s = 1.0 + DEP / a;
                double xmax = a * log(s + sqrt(s * s - 1.0));
                for (int k = 0; k < CAT_NP; k++) {
                    double frac = (double)k / (CAT_NP - 1.0);
                    double xc = xmax * (1.0 - frac);
                    double depth = DEP - a * (0.5 * (exp(xc / a) + exp(-xc / a)) - 1.0);
                    if (depth < 0.0) depth = 0.0;
                    if (depth > DEP) depth = DEP;
                    cat_x120[base + k] = G.xo + xfair[i] + sides[i] * (xmax - xc);
                    cat_y120[base + k] = -depth;
                }
            }
        }
    }

    if (traj_x150 && traj_y150) {
        int n = G.traj_cnt;
        for (int k = 0; k < TRAJ_N; k++) {
            int idx = (n == 0) ? 0 : (k < n ? k : n - 1);
            traj_x150[k] = (n == 0) ? 0.0 : G.traj_x[idx];
            traj_y150[k] = (n == 0) ? 0.0 : G.traj_y[idx];
        }
    }
    return 0;
}

/* 字符串替换工具 (用于 HTML 报告模板) */
static void replace_all(char *buf, size_t cap, const char *key, const char *val) {
    char *pos;
    size_t klen = strlen(key), vlen = strlen(val);
    while ((pos = strstr(buf, key)) != NULL) {
        size_t tail = strlen(pos + klen);
        if ((size_t)(pos - buf) + vlen + tail + 1 >= cap) break;
        memmove(pos + vlen, pos + klen, tail + 1);
        memcpy(pos, val, vlen);
    }
}

/* ==================== 导出函数 6: 黑匣子 CSV 录波 & 一键 HTML 报告 ==================== */
EXPORT int __cdecl MG_ExportStorage(
    const char *template_path, const char *out_html_path,
    const char *csv_log_path, int save_csv_row)
{
    if (!G.inited) MG_Reset();

    /* 1) 追加 CSV 黑匣子行 */
    if (save_csv_row && csv_log_path && csv_log_path[0]) {
        int need_header = (strcmp(G.last_csv_path, csv_log_path) != 0);
        FILE *fc = fopen(csv_log_path, "a");
        if (fc) {
            if (need_header) {
                fseek(fc, 0, SEEK_END);
                if (ftell(fc) == 0) {
                    fprintf(fc, "t,TA1,TA2,TA3,TA4,TB1,TB2,TB3,TB4,f1_L1,K_L1,HI_all,code_L1,xo,yo,temp\n");
                }
                strncpy(G.last_csv_path, csv_log_path, sizeof(G.last_csv_path) - 1);
            }
            fprintf(fc, "%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.4f,%.2f,%.1f,%d,%.2f,%.2f,%.2f\n",
                    G.t, G.TA[0], G.TA[1], G.TA[2], G.TA[3],
                    G.TB[0], G.TB[1], G.TB[2], G.TB[3],
                    G.f1[0], G.Kt[0], G.HIall, G.code[0], G.xo, G.yo, G.temp);
            fclose(fc);
        }
    }

    /* 2) 生成 HTML 报告 */
    if (template_path && template_path[0] && out_html_path && out_html_path[0]) {
        FILE *ft = fopen(template_path, "rb");
        if (!ft) return -1;
        static char html[65536];
        size_t nr = fread(html, 1, sizeof(html) - 1, ft);
        fclose(ft);
        html[nr] = '\0';

        char tmp[256], rows[8192];
        now_str(tmp, sizeof(tmp)); replace_all(html, sizeof(html), "{{REPORT_TIME}}", tmp);
        replace_all(html, sizeof(html), "{{DATA_SOURCE}}", "深水海洋动力学多工况仿真引擎");
        snprintf(tmp, sizeof(tmp), "%.1f", G.cur_Hs); replace_all(html, sizeof(html), "{{HS}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.1f", G.cur_Tp); replace_all(html, sizeof(html), "{{TP}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.2f", G.cur_Uc); replace_all(html, sizeof(html), "{{UC}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.1f", G.temp);   replace_all(html, sizeof(html), "{{TEMP}}", tmp);
        replace_all(html, sizeof(html), "{{HUM}}", "68");

        snprintf(tmp, sizeof(tmp), "%.1f", G.HIall); replace_all(html, sizeof(html), "{{HI_ALL}}", tmp);
        if (G.worst > 0) snprintf(tmp, sizeof(tmp), "L%d 缆", G.worst);
        else snprintf(tmp, sizeof(tmp), "全部健康");
        replace_all(html, sizeof(html), "{{WORST_LINE}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.1f", G.xo); replace_all(html, sizeof(html), "{{XO}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.1f", G.yo); replace_all(html, sizeof(html), "{{YO}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.1f", G.life_yr); replace_all(html, sizeof(html), "{{LIFE_YR}}", tmp);

        const char *kTA[4] = {"{{TA1}}", "{{TA2}}", "{{TA3}}", "{{TA4}}"};
        const char *kTB[4] = {"{{TB1}}", "{{TB2}}", "{{TB3}}", "{{TB4}}"};
        const char *kF[4]  = {"{{F1}}",  "{{F2}}",  "{{F3}}",  "{{F4}}"};
        const char *kK[4]  = {"{{K1}}",  "{{K2}}",  "{{K3}}",  "{{K4}}"};
        const char *kHI[4] = {"{{HI1}}", "{{HI2}}", "{{HI3}}", "{{HI4}}"};
        const char *kDG[4] = {"{{DIAG1}}", "{{DIAG2}}", "{{DIAG3}}", "{{DIAG4}}"};

        int max_cd = 0;
        for (int i = 0; i < 4; i++) {
            snprintf(tmp, sizeof(tmp), "%.1f", G.TA[i]); replace_all(html, sizeof(html), kTA[i], tmp);
            snprintf(tmp, sizeof(tmp), "%.1f", G.TB[i]); replace_all(html, sizeof(html), kTB[i], tmp);
            snprintf(tmp, sizeof(tmp), "%.3f", G.f1[i]); replace_all(html, sizeof(html), kF[i], tmp);
            snprintf(tmp, sizeof(tmp), "%.2f", G.Kt[i]); replace_all(html, sizeof(html), kK[i], tmp);
            snprintf(tmp, sizeof(tmp), "%.0f", G.HI[i]); replace_all(html, sizeof(html), kHI[i], tmp);
            const char *cls = (G.code[i] == 0) ? "badge-ok" : ((G.code[i] <= 2) ? "badge-warn" : "badge-err");
            snprintf(tmp, sizeof(tmp), "<span class=\"%s\">%s</span>", cls, DIAG_UTF8[G.code[i]]);
            replace_all(html, sizeof(html), kDG[i], tmp);
            if (G.code[i] > max_cd) max_cd = G.code[i];
        }

        snprintf(tmp, sizeof(tmp), "%.1f", G.t);       replace_all(html, sizeof(html), "{{RUN_SEC}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.3e", G.Dacc[0]); replace_all(html, sizeof(html), "{{D_ACC}}", tmp);
        snprintf(tmp, sizeof(tmp), "%.2f", G.Smax_L1); replace_all(html, sizeof(html), "{{S_MAX}}", tmp);

        rows[0] = '\0';
        int start = (G.alarm_cnt > 12) ? (G.alarm_cnt - 12) : 0;
        for (int i = start; i < G.alarm_cnt; i++) {
            snprintf(tmp, sizeof(tmp), "<tr><td>%s</td><td style=\"text-align:left;\">%s</td></tr>\n",
                     G.alarm_ts[i], G.alarm_txt[i]);
            if (strlen(rows) + strlen(tmp) + 1 < sizeof(rows)) strcat(rows, tmp);
        }
        replace_all(html, sizeof(html), "{{ALARM_ROWS}}", rows);

        const char *adv = "四根系泊缆当前均处于健康作业区间，倾角法与频率法张力一致性良好，建议保持常态化在线监测。";
        if (max_cd == 1) adv = "检测到倾角法张力与振动频率法存在显著单侧偏移，判定为【倾角传感器零点漂移】，并非真实结构损伤。建议运维人员复核导缆孔倾角仪固定支架与标定零点，暂无需停产减载。";
        else if (max_cd == 2) adv = "检测到目标缆一阶固有频率明显左移且频率法张力低于倾角法，判定为【腐蚀或海生物附着引起的刚度/线密度退化】。建议纳入近期 ROV 水下巡检计划并评估清理海生物。";
        else if (max_cd == 3) adv = "检测到高频加速度峭度异常飙升，判定为【疑似断丝/断股瞬态冲击事件】。建议提高采样告警灵敏度，尽快安排水下 ROV 对目标缆近距无损检测，防止发展为整缆断裂。";
        else if (max_cd == 4) adv = "恶劣海况下出现系泊缆【松弛-张紧（Snap Load）冲击】，疲劳损伤累积速率显著加快。建议监控平台纵荡位移，必要时调整压载或辅助动力定位（DP）系统缓解冲击。";
        else if (max_cd == 5) adv = "目标缆峰值张力已超过 DNV-OS-E301 完整工况安全限值（MBL/1.67）。请立即启动高海况防台预案并限制平台载荷。";
        else if (max_cd == 6) adv = "紧急报警！目标系泊缆已发生【断裂失效】，平台出现大幅水平漂移且对侧系泊缆联动失稳。请立即执行平台紧急关井/解脱预案，调用守护拖轮协助定位，严防海底立管拉断引发溢油事故！";
        replace_all(html, sizeof(html), "{{ADVICE_TEXT}}", adv);

        FILE *fo = fopen(out_html_path, "wb");
        if (!fo) return -2;
        fwrite(html, 1, strlen(html), fo);
        fclose(fo);
    }
    return 0;
}
