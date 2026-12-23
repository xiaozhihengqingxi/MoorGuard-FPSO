/* MoorGuard-FPSO 公式节点离线验证程序
 * 把 Source/FormulaNode/FN0x_*.txt 原样 #include 进 C 函数里编译运行,
 * 用来验证 LabVIEW 公式节点里的代码逻辑与数值结果(公式节点语法是 C 的子集)。
 * 编译: gcc -std=gnu99 -O2 fn_harness.c -o fn_harness.exe -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* ---- 把 LabVIEW 公式节点的内置名映射到 C ---- */
#define float64 double
#define int32 int
#define pi 3.14159265358979323846
#define ln(x) log(x)
#define abs(x) fabs(x)
#define min(a, b) fmin((a), (b))
#define max(a, b) fmax((a), (b))
#define sizeOfDim(a, d) SZ_##a##_##d
static unsigned long long rs = 12345ULL;
static double lv_rand(void) {
    rs = rs * 6364136223846793005ULL + 1442695040888963407ULL;
    return (double)((rs >> 11) & ((1ULL << 53) - 1)) / 9007199254740992.0;
}
#define rand() lv_rand()

#define NBLK 20 /* 每块采样点数(0.2 s) */

static void fn01(int N, double fs, double t0, double Hs, double Tp, double Uc, int cond, double sev, int tgt,
                 double noise, double tc, double ang[4][NBLK], double acc[4][NBLK], double Ttru[4][NBLK],
                 double *st, double *xo_, double *yo_, double *temp_) {
    double xo, yo, temp;
#include "../Source/FormulaNode/FN01_Sim_Engine.txt"
    *xo_ = xo; *yo_ = yo; *temp_ = temp;
}

static void fn02(int SZ_ang_1, double ang[4][SZ_ang_1], double TA[4][SZ_ang_1]) {
#include "../Source/FormulaNode/FN02_Tension_From_Angle.txt"
}

static void fn03(int SZ_P_0, double *P, double df, double flo, double fhi, double mu, double Lv,
                 double *fpk_, double *pk_, double *TB_) {
    double fpk, pk, TB;
#include "../Source/FormulaNode/FN03_Peak_Freq_Tension.txt"
    *fpk_ = fpk; *pk_ = pk; *TB_ = TB;
}

static void fn04(int SZ_x_0, double *x, double *Kt_, double *CF_, double *RMS_) {
    double Kt, CF, RMS;
#include "../Source/FormulaNode/FN04_Kurtosis_Crest.txt"
    *Kt_ = Kt; *CF_ = CF; *RMS_ = RMS;
}

static void fn05(int SZ_x_0, double *x, double gate, double A, double aD, double mexp, double binw,
                 double *rng, double *cnt, int SZ_hist_0, double *hist, double *nc_, double *D_, double *Smax_) {
    double nc, D, Smax;
#include "../Source/FormulaNode/FN05_Rainflow_Miner.txt"
    *nc_ = nc; *D_ = D; *Smax_ = Smax;
}

static void fn06(double *TA, double *TB, double *TA0, double *TB0, double *Kt, double *Tmin, double *Tmax,
                 double *angm, double MBL, double T0, double Kth, double rth, double *code, double *HI,
                 double *HIall_, double *worst_) {
    double HIall, worst;
#include "../Source/FormulaNode/FN06_Diagnosis_Fusion.txt"
    *HIall_ = HIall; *worst_ = worst;
}

/* ---- 模拟 LabVIEW 自带函数: 4阶巴特沃斯高通 (两节二阶) ---- */
static void butter_hp4(const double *x, double *y, int n, double fs, double fc) {
    const double Qs[2] = {0.54119610, 1.30656296};
    double tmp[4096];
    memcpy(tmp, x, sizeof(double) * n);
    for (int s = 0; s < 2; s++) {
        double w0 = 2 * pi * fc / fs, al = sin(w0) / (2 * Qs[s]), c = cos(w0);
        double b0 = (1 + c) / 2, b1 = -(1 + c), b2 = (1 + c) / 2, a0 = 1 + al, a1 = -2 * c, a2 = 1 - al;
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

/* ---- 模拟 "FFT功率谱": 去均值 + 汉宁窗, 只算 0..nb-1 号谱线 ---- */
static void power_spectrum(const double *x, int n, double *P, int nb) {
    double m = 0;
    for (int i = 0; i < n; i++) m += x[i];
    m /= n;
    for (int k = 0; k < nb; k++) {
        double re = 0, im = 0;
        for (int i = 0; i < n; i++) {
            double w = 0.5 * (1 - cos(2 * pi * i / n));
            double v = (x[i] - m) * w;
            re += v * cos(2 * pi * k * i / n);
            im -= v * sin(2 * pi * k * i / n);
        }
        P[k] = (re * re + im * im) / ((double)n * n);
    }
}

#define FS 100.0
#define TSIM 180.0
#define NTOT 18000
#define WIN 2048
#define NPS 200

static double angH[4][NTOT], accH[4][NTOT], TAH[4][NTOT], TtH[4][NTOT];

int main(int argc, char **argv) {
    const char *names[6] = {"normal", "typhoon_snap", "corrosion", "angle_drift", "wire_break", "line_break"};
    const double Hs = 3.0, Tp = 10.0, Uc = 0.8, noise = 0.3, tc = 60.0;
    const double mu = 170.0, Lv = 40.0, MBL = 12000.0, T0 = 1950.0, Kth = 5.0, rth = 0.08;
    const double Aarea = 2 * pi * 0.12 * 0.12 / 4, aD = 6.0e10, mexp = 3.0, gate = 5.0, binw = 20.0;
    FILE *summ = fopen("results/summary.txt", "w");

    for (int cond = 0; cond < 6; cond++) {
        int tgt = 0;
        double sev = 1.0;
        double st[16] = {0};
        double TA0[4] = {0}, TB0[4] = {0}, Dacc[4] = {0};
        int lastRF = 0;
        char fn[128];
        sprintf(fn, "results/feat_%d_%s.csv", cond, names[cond]);
        FILE *ff = fopen(fn, "w");
        sprintf(fn, "results/wave_%d_%s.csv", cond, names[cond]);
        FILE *fw = fopen(fn, "w");
        fprintf(ff, "t");
        for (int i = 0; i < 4; i++) fprintf(ff, ",TA%d,TB%d,f%d,K%d,Tmin%d,code%d,HI%d,Ttrue%d,D%d", i+1, i+1, i+1, i+1, i+1, i+1, i+1, i+1, i+1);
        fprintf(ff, ",HIall,worst,lifeL1,xo,yo\n");
        fprintf(fw, "t,TA1,Tt1,TA2,Tt2,TA3,Tt3,TA4,Tt4,ang1,acc1\n");

        int nblk = NTOT / NBLK;
        double xo = 0, yo = 0, temp = 0;
        for (int b = 0; b < nblk; b++) {
            double ang[4][NBLK], acc[4][NBLK], Tt[4][NBLK], TA[4][NBLK];
            double t0 = b * NBLK / FS;
            memset(ang, 0, sizeof ang); memset(acc, 0, sizeof acc); memset(Tt, 0, sizeof Tt); memset(TA, 0, sizeof TA);
            fn01(NBLK, FS, t0, Hs, Tp, Uc, cond, sev, tgt, noise, tc, ang, acc, Tt, st, &xo, &yo, &temp);
            fn02(NBLK, ang, TA);
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < NBLK; j++) {
                    int k = b * NBLK + j;
                    angH[i][k] = ang[i][j]; accH[i][k] = acc[i][j]; TAH[i][k] = TA[i][j]; TtH[i][k] = Tt[i][j];
                }
            int nNow = (b + 1) * NBLK;
            for (int j = 0; j < NBLK; j += 10) {
                int k = b * NBLK + j;
                fprintf(fw, "%.2f", k / FS);
                for (int i = 0; i < 4; i++) fprintf(fw, ",%.2f,%.2f", TAH[i][k], TtH[i][k]);
                fprintf(fw, ",%.4f,%.4f\n", angH[0][k], accH[0][k]);
            }
            /* 雨流: 每满 WIN 个新点处理一次 */
            if (nNow - lastRF >= WIN) {
                for (int i = 0; i < 4; i++) {
                    double rng[WIN] = {0}, cnt[WIN] = {0}, hist[20] = {0}, nc, D, Smax;
                    fn05(WIN, &TAH[i][lastRF], gate, Aarea, aD, mexp, binw, rng, cnt, 20, hist, &nc, &D, &Smax);
                    Dacc[i] += D;
                }
                lastRF = nNow;
            }
            /* 每 1 s 做一次特征提取与诊断 */
            if ((b + 1) % 5 == 0 && nNow >= WIN) {
                double t = nNow / FS;
                double TAm[4], TBv[4], fpk[4], Kt[4], Tmin[4], Tmax[4], angm[4], code[4] = {0}, HI[4] = {0}, Ttm[4];
                for (int i = 0; i < 4; i++) {
                    int s0 = nNow - WIN;
                    double sum = 0, sT = 0; Tmin[i] = 1e9; Tmax[i] = -1e9;
                    for (int k = s0; k < nNow; k++) {
                        sum += TAH[i][k]; sT += TtH[i][k];
                        if (TAH[i][k] < Tmin[i]) Tmin[i] = TAH[i][k];
                        if (TAH[i][k] > Tmax[i]) Tmax[i] = TAH[i][k];
                    }
                    TAm[i] = sum / WIN; Ttm[i] = sT / WIN;
                    double a1 = 0; for (int k = nNow - 100; k < nNow; k++) a1 += angH[i][k]; angm[i] = a1 / 100;
                    double P[NPS], pk;
                    power_spectrum(&accH[i][s0], WIN, P, NPS);
                    fn03(NPS, P, FS / WIN, 0.5, 5.0, mu, Lv, &fpk[i], &pk, &TBv[i]);
                    double seg[1024], hp[1024], CF, RMS;
                    double m = 0; for (int k = 0; k < 1024; k++) { seg[k] = accH[i][nNow - 1024 + k]; m += seg[k]; }
                    m /= 1024; for (int k = 0; k < 1024; k++) seg[k] -= m;
                    butter_hp4(seg, hp, 1024, FS, 8.0);
                    fn04(512, &hp[512], &Kt[i], &CF, &RMS);
                }
                if (fabs(t - 40.0) < 0.05) for (int i = 0; i < 4; i++) { TA0[i] = TAm[i]; TB0[i] = TBv[i]; }
                double HIall, worst;
                fn06(TAm, TBv, TA0, TB0, Kt, Tmin, Tmax, angm, MBL, T0, Kth, rth, code, HI, &HIall, &worst);
                double rate = Dacc[0] / (lastRF / FS) * 31557600.0;
                double life = rate > 0 ? 1.0 / rate : 0;
                fprintf(ff, "%.1f", t);
                for (int i = 0; i < 4; i++) fprintf(ff, ",%.1f,%.1f,%.4f,%.2f,%.1f,%d,%.1f,%.1f,%.3e", TAm[i], TBv[i], fpk[i], Kt[i], Tmin[i], (int)code[i], HI[i], Ttm[i], Dacc[i]);
                fprintf(ff, ",%.1f,%d,%.2f,%.2f,%.2f\n", HIall, (int)worst, life, xo, yo);
                if (fabs(t - 50.0) < 0.05 || fabs(t - 120.0) < 0.05 || fabs(t - 179.0) < 0.05 || fabs(t-179.2)<0.05) {
                    fprintf(summ, "[%s] t=%.0fs HIall=%.1f worst=L%d life(L1)=%.1f yr off=(%.1f,%.1f)m\n", names[cond], t, HIall, (int)worst, life, xo, yo);
                    for (int i = 0; i < 4; i++)
                        fprintf(summ, "   L%d: Ttrue=%7.1f TA=%7.1f (err %+5.2f%%) TB=%7.1f (err %+5.2f%%) f1=%.3fHz K=%5.2f Tmin=%7.1f code=%d HI=%.0f\n",
                                i + 1, Ttm[i], TAm[i], 100 * (TAm[i] / Ttm[i] - 1), TBv[i], 100 * (TBv[i] / Ttm[i] - 1), fpk[i], Kt[i], Tmin[i], (int)code[i], HI[i]);
                }
            }
        }
        fclose(ff); fclose(fw);
    }
    fclose(summ);
    printf("done\n");
    return 0;
}
