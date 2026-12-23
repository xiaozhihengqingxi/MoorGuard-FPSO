#ifndef MOORGUARD_CORE_H
#define MOORGUARD_CORE_H

#ifdef __cplusplus
extern "C" {
#endif

/* 1. 系统初始化/复位引擎 */
int MG_Reset(void);

/* 2. 实时海况仿真与数据推进引擎 (每次推进 0.2s) */
int MG_Step(
    double Hs,
    double Tp,
    double Uc,
    int cond,
    double sev,
    int tgt,
    double noise,
    double *t_out,
    double *xo_out,
    double *yo_out,
    double *temp_out,
    double TA_cur4[4],
    double acc_raw20[20],
    double acc_hp20[20]);

/* 3. 基线标定(action=0) / 清零疲劳(action=1) */
int MG_Control(int action);

/* 4. 四维损伤诊断与雨流疲劳结果读取 */
int MG_GetDiagnosis(
    double TA4[4],
    double TB4[4],
    double f1_4[4],
    double Kt4[4],
    double HI4[4],
    int code4[4],
    double *HIall,
    int *worst,
    double *Dacc_L1,
    double *Smax_L1,
    double *life_yr,
    double *nc_L1,
    double rf_hist20[20],
    char alarm_msg[256],
    int msg_len);

/* 5. 时频图谱与数字孪生坐标引擎 */
int MG_GetVisuals(
    double fft_spec120[120],
    double waterfall3600[3600],
    double wave_x60[60],
    double wave_y60[60],
    double cat_x120[120],
    double cat_y120[120],
    double traj_x150[150],
    double traj_y150[150]);

/* 6. 黑匣子 CSV 录波与一键 HTML 报告生成 */
int MG_ExportStorage(
    const char *template_path,
    const char *out_html_path,
    const char *csv_log_path,
    int save_csv_row);

#ifdef __cplusplus
}
#endif

#endif
