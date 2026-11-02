from pathlib import Path
import re
root=Path.cwd()
paths=[p for folder in ['Algorithm','Tasks','Applications','Kinematics','Core','DynamicDesign/tests'] for p in Path(folder).rglob('*') if p.suffix in ['.c','.h']]
mapping={'L_t_set_mm':'Lt_set','L_t_mm':'Lt','leg_axis_angle_rad':'angle','theta_rel_body_rad':'theta_b','L_t_dot_mm_s':'dLt','theta_rel_body_dot_rad_s':'dtheta_b','last_L_t_mm':'last_Lt','last_leg_axis_angle_rad':'last_angle','F_roll_N':'F_roll','T_p_Nmm':'Tp','F_axis_N':'F','F_tangent_N':'Ft','F_fk_x_N':'Fx','F_fk_y_N':'Fy','F_spring_N':'F_spring','F_gravity_N':'F_gravity','F_axis_applied_N':'F_out','T_p_applied_Nmm':'Tp_out','tau_request_a_Nm':'tau_a_req','tau_request_b_Nm':'tau_b_req','L_t_ddot_mm_s2':'ddLt','theta_rad':'theta','dtheta_rad_s':'dtheta','x_m':'x','v_m_s':'v','phi_rad':'phi','dphi_rad_s':'dphi','T_Nm':'T','Tp_Nmm':'Tp','v_L_m_s':'vL','v_R_m_s':'vR','theta_avg_rad':'theta','dtheta_avg_rad_s':'dtheta','Tp_common_Nmm':'Tp','roll_f_N':'F_roll','anti_Nmm':'Tp_anti','theta_rel_R_rad':'theta_b_R','theta_rel_R_dot_rad_s':'dtheta_b_R'}
pattern=re.compile(r'\b('+ '|'.join(mapping)+r')\b')
backup=Path('tmp/leg_readability_before');backup.mkdir(exist_ok=True)
changed=[]
for p in paths:
 b=p.read_bytes()
 try:s=b.decode('utf-8');enc='utf-8'
 except UnicodeDecodeError:s=b.decode('gbk');enc='gbk'
 t=pattern.sub(lambda m:mapping[m[0]],s)
 if t!=s:
  dst=backup/p;dst.parent.mkdir(parents=True,exist_ok=True)
  if not dst.exists():dst.write_bytes(b)
  p.write_bytes(t.encode(enc));changed.append(str(p))
print('Renamed:',changed)
def read(p):return Path(p).read_bytes().decode('gbk').replace('\r\r\n','\n').replace('\r\n','\n')
def write(p,s):Path(p).write_bytes(s.replace('\n','\r\n').encode('gbk'))
p='Algorithm/balance.c';s=read(p)
s=s.replace('static float limit(float value, float bound)','static float limit(float value, float bound)')
a=s.index('    // 姿态与本腿世界系腿角');b=s.index('    // LQR 状态顺序',a)
state=s[a:b]
# State conversion consumes scalar body-relative angles; no VMC dependency in calculation.
state=state.replace('vmc->theta_b','theta_b').replace('vmc->dtheta_b','dtheta_b')
start=s.index('/**',s.index('void Balance_Reset'))
s=s[:start]+"""/**
 * @brief 更新单腿动力学状态，左右腿使用同一接口
 * @param bal 单腿状态
 * @param sh 共享轮心位移和速度 [m, m/s]
 * @param theta_b 机体系腿角 [rad]，等于 theta+phi
 * @param dtheta_b 机体系腿角速度 [rad/s]
 * @param ins 本周期姿态快照
 * @return 无
 */
void Balance_StateUpdate(balance_t *bal, const balance_shared_t *sh,
                         float theta_b, float dtheta_b, const INS_t *ins)
{
"""+state+"""}

/**
 * @brief 双腿状态取平均，左腿任务调用一次
 * @param sh 共享动力学状态，x/v 由轮速积分接口维护
 * @param left 左腿动力学状态
 * @param right 右腿动力学状态
 * @return 无
 */
void Balance_MeanUpdate(balance_shared_t *sh, const balance_t *left,
                        const balance_t *right)
{
    sh->theta = 0.5f * (left->theta + right->theta);
    sh->dtheta = 0.5f * (left->dtheta + right->dtheta);
}

/**
 * @brief 根据共享状态计算一次对称 LQR 输出
 * @param bal 提供机体俯仰，接收 T [N*m]、Tp [N*mm]
 * @param sh 共享动力学状态
 * @return 无
 */
void Balance_LQRCalc(balance_t *bal, const balance_shared_t *sh)
{
"""+s[b:]
s += """
//保留旧调用入口，任务内分别调用状态更新和 LQR
void Balance_Update(balance_t *bal, const balance_shared_t *sh,
                    const vmc_t *vmc, const INS_t *ins)
{
    Balance_StateUpdate(bal, sh, vmc->theta_b, vmc->dtheta_b, ins);
    Balance_LQRCalc(bal, sh);
}
"""
s=s.replace('float wheel_torque_Nm','float T').replace('wheel_torque_Nm','T').replace('float hip_torque_Nm','float Tp').replace('hip_torque_Nm','Tp').replace('hip_torque_Nmm','Tp_mm').replace('state_error','err')
# Remove unused helper from old version.
s=re.sub(r'// 对称限幅\nstatic float limit.*?\n}\n','',s,flags=re.S)
write(p,s)
p='Algorithm/balance.h';s=read(p);i=s.index('float Balance_WheelVelocity')
s=s[:i]+"""//状态更新与计算分开，角度输入为已完成镜像换算的机体系值
void Balance_StateUpdate(balance_t *bal, const balance_shared_t *sh,
                         float theta_b, float dtheta_b, const INS_t *ins);
void Balance_MeanUpdate(balance_shared_t *sh, const balance_t *left,
                        const balance_t *right);
void Balance_LQRCalc(balance_t *bal, const balance_shared_t *sh);

"""+s[i:];write(p,s)
p='Tasks/Leg_Tasks.c';s=read(p).replace('balance_t bal_left;','balance_t bal_left, bal_right;')
a=s.index('        // ---- 共享状态集中计算');b=s.index('        // 公共横滚',a)
block=s[a:b]
# Keep feedback snapshot for anti-split in caller; encapsulate integration, reset, state and mean.
x=block.index('        // 对称模态状态');block=block[:x]+"""        Balance_StateUpdate(&bal_left, &bal_sh, vmc_left_s.theta_b,
                            vmc_left_s.dtheta_b, ins);
        Balance_StateUpdate(&bal_right, &bal_sh, thR, dthR, ins);
        Balance_MeanUpdate(&bal_sh, &bal_left, &bal_right);
"""
block=block.replace('float thR, dthR;','float thR, dthR;')
helper="""/**
 * @brief 更新双腿动力学状态与共享平均值，仅左任务调用
 * @param ins 同一周期的机体姿态快照
 * @param dt 积分周期 [s]
 * @return 无
 */
static void updateBalanceState(const INS_t *ins, float dt)
{
"""+ '\n'.join(line[4:] if line.startswith('    ') else line for line in block.splitlines())+'\n}\n\n'
s=s[:a]+"""        updateBalanceState(&ins, dt);    //双腿状态更新及共享平均
        Balance_LQRCalc(&bal_left, &bal_sh); //对称 LQR 只计算一次

        float thR, dthR;
        taskENTER_CRITICAL();
        thR = bal_sh.theta_b_R;
        dthR = bal_sh.dtheta_b_R;
        taskEXIT_CRITICAL();

"""+s[b:]
i=s.index('/**',s.index('static int leg_safety_ok'));s=s[:i]+helper+s[i:]
write(p,s)
