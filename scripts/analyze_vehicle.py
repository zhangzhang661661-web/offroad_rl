#!/usr/bin/env python3
"""Evaluate declared engineering tolerances and plot unsmoothed physical data."""
import csv,json,math,pathlib,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=pathlib.Path(__file__).resolve().parents[1]
W=('fl','fr','rl','rr')
def load_case(path):
    a=np.genfromtxt(path/'raw.csv',delimiter=',',names=True)
    d={k:a[k] for k in a.dtype.names};p=json.loads((path/'parameters.json').read_text())
    commands=np.genfromtxt(path/'commands.csv',delimiter=',',names=True)
    indices=np.searchsorted(commands['end_s'],d['t']-1e-9,side='left')
    d['drive_cmd_nm']=commands['drive_nm_per_wheel'][indices]
    d['brake_cmd_nm']=commands['brake_nm_per_wheel'][indices]
    for w in W:
        d[w+'_drive_cmd_nm']=d['drive_cmd_nm'];d[w+'_brake_cmd_nm']=d['brake_cmd_nm']
        d[w+'_slip_speed']=d[w+'_omega']*p['baseline']['wheel_radius']-d['vx_body']
        d[w+'_brake_power_W']=-d['brake_cmd_nm']*np.tanh(d[w+'_omega_before']/p['baseline']['brake_regularization_rad_s'])*d[w+'_omega_before']
    d['total_normal_N']=sum(d[w+'_normal_N'] for w in W)
    d['total_traction_N']=sum(d[w+'_traction_N'] for w in W)
    d['net_external_long_N']=d['total_traction_N']-p['total_mass_kg']*9.81*math.sin(math.radians(p['slope_deg']))
    d['momentum_residual_N']=d['net_external_long_N']-p['total_mass_kg']*d['com_a_long']
    with (path/'timeseries.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(d);writer.writerows(zip(*d.values()))
    return d,p

def main(test,root):
    tests=json.loads((root.parent/'tests.json').read_text());th=tests['thresholds']
    results={};all_checks={};cases={}
    def check(key,value): all_checks[key]=bool(value)
    for path in sorted(root.iterdir()):
        if not path.is_dir() or not (path/'raw.csv').exists():continue
        d,p=load_case(path);cases[path.name]=(d,p);t=d['t'];steady=t>=tests['settle_s'];r=p['baseline']['wheel_radius']
        checks={};m={}
        def ck(key,value): checks[key]=bool(value)
        expected_rows=round(p['segments'][-1][0]/tests['step_s'])
        ck('complete_uniform_timestamps',len(t)==expected_rows and np.allclose(np.diff(t),tests['step_s'],atol=1e-8))
        ck('server_exit_clean',json.loads((path/'shutdown.json').read_text())['returncode']==0)
        ck('finite_state',all(np.all(np.isfinite(d[k])) for k in ['x','y','z','vx_body','roll','pitch','yaw']))
        ck('finite_acceleration_after_first_sample',np.all(np.isfinite(d['com_a_long'][1:])))
        m['max_penetration_m']=max(float(np.max(d[w+'_penetration'])) for w in W)
        m['min_wheel_clearance_m']=min(float(np.min(d[w+'_clearance'])) for w in W)
        ck('no_deep_penetration',m['max_penetration_m']<th['penetration_m'] and m['min_wheel_clearance_m']>-th['penetration_m'])
        m['max_roll_rad']=float(np.max(np.abs(d['roll'])))
        m['max_pitch_error_rad']=float(np.max(np.abs(d['pitch']+math.radians(p['slope_deg']))))
        ck('no_flip',max(m['max_roll_rad'],m['max_pitch_error_rad'])<th['tilt_rad'])
        m['max_lateral_m']=float(np.max(np.abs(d['y'])));ck('straight',m['max_lateral_m']<th['lateral_m'])
        ck('chassis_not_grounded',np.max(d['chassis_contacts'])==0)
        m['contact_fraction']={w:float(np.mean(d[w+'_contacts'][steady]>0)) for w in W}
        ck('all_wheels_contact_after_settle',min(m['contact_fraction'].values())>=th['wheel_contact_fraction'])
        load=p['total_mass_kg']*9.81*math.cos(math.radians(p['slope_deg']))
        m['mean_normal_N']=float(np.mean(d['total_normal_N'][steady]));m['expected_normal_N']=load
        ck('normal_load_matches_weight',abs(m['mean_normal_N']/load-1)<th['load_relative_error'])
        m['max_torque_error_nm']=max(float(np.max(np.abs(d[w+'_tau']-(d['drive_cmd_nm']-d['brake_cmd_nm']*np.tanh(d[w+'_omega_before']/p['baseline']['brake_regularization_rad_s']))))) for w in W)
        ck('actuator_matches_command_and_brake_law',m['max_torque_error_nm']<th['torque_error_nm'])
        m['final_vx_m_s']=float(np.mean(d['vx_body'][t>=t[-1]-.2]))
        if test=='rest':
            m['max_settled_speed_m_s']=float(np.max(np.sqrt(d['vx_body'][steady]**2+d['vy_body'][steady]**2)))
            m['settled_z_range_m']=float(np.ptp(d['z'][steady]))
            m['max_settled_vertical_speed_m_s']=float(np.max(np.abs(d['vz_world'][steady])))
            m['max_settled_angular_speed_rad_s']=float(np.max(np.sqrt(sum(d[k][steady]**2 for k in ['wx_body','wy_body','wz_body']))))
            ck('no_sustained_rotation',m['max_settled_angular_speed_rad_s']<0.02)
            ck('stationary',max(m['max_settled_speed_m_s'],m['max_settled_vertical_speed_m_s'])<th['rest_speed_m_s'])
            ck('no_sustained_bounce',m['settled_z_range_m']<th['rest_height_range_m'])
        if test in ('acceleration','mass'):
            window=(t>=2.2)&(t<=5.8)
            m['mean_acceleration_m_s2']=float(np.mean(d['com_a_long'][window]))
            m['velocity_fit_acceleration_m_s2']=float(np.polyfit(t[window],d['com_v_long'][window],1)[0])
            m['rolling_prediction_m_s2']=4*tests['drive_nm_per_wheel']/r/p['effective_rolling_mass_kg']
            m['mean_traction_N']=float(np.mean(d['total_traction_N'][window]))
            m['mean_net_force_N']=float(np.mean(d['net_external_long_N'][window]))
            m['momentum_relative_error']=abs(m['mean_net_force_N']-p['total_mass_kg']*m['mean_acceleration_m_s2'])/max(abs(m['mean_net_force_N']),1)
            m['max_slip_speed_m_s']=max(float(np.max(np.abs(d[w+'_slip_speed'][window]))) for w in W)
            ck('positive_acceleration',m['mean_acceleration_m_s2']>0)
            ck('rolling_order_of_magnitude',abs(m['mean_acceleration_m_s2']/m['rolling_prediction_m_s2']-1)<th['acceleration_relative_error'])
            ck('low_slip',m['max_slip_speed_m_s']<th['slip_speed_m_s'])
            ck('contact_force_matches_momentum',m['momentum_relative_error']<th['momentum_relative_error'])
        if test=='braking':
            onset=np.flatnonzero(t>=5)[0];speed=float(d['vx_body'][onset-1]);m['speed_before_brake_m_s']=speed
            moving=(t>5.02)&(d['vx_body']>.2)
            m['mean_moving_brake_acceleration_m_s2']=float(np.mean(d['com_a_long'][moving])) if np.any(moving) else None
            m['min_brake_speed_m_s']=float(np.min(d['vx_body'][t>5]))
            m['maximum_brake_power_W']=max(float(np.max(d[w+'_brake_power_W'])) for w in W)
            stop=np.flatnonzero((t>5)&(np.abs(d['vx_body'])<th['brake_final_speed_m_s']))
            m['time_to_threshold_s']=float(t[stop[0]]-5) if len(stop) else None
            ck('brake_started_from_motion',speed>.5)
            ck('decelerates',m['mean_moving_brake_acceleration_m_s2'] is not None and m['mean_moving_brake_acceleration_m_s2']<0)
            ck('brake_dissipative',m['maximum_brake_power_W']<=1e-10)
            ck('slows_to_threshold',abs(m['final_vx_m_s'])<th['brake_final_speed_m_s'])
            ck('no_reverse_drive',m['min_brake_speed_m_s']>th['brake_reverse_speed_m_s'])
        if test=='slope':
            window=(t>=2)&(t<=5.5)
            m['mean_acceleration_m_s2']=float(np.mean(d['com_a_long'][window]))
            m['rolling_prediction_m_s2']=-p['total_mass_kg']*9.81*math.sin(math.radians(p['slope_deg']))/p['effective_rolling_mass_kg']
            m['displacement_along_slope_m']=float((d['x'][-1]-d['x'][0])*math.cos(math.radians(p['slope_deg']))+(d['z'][-1]-d['z'][0])*math.sin(math.radians(p['slope_deg'])))
            ck('rolls_downhill_without_drive_or_brake',m['final_vx_m_s']<-.5 and m['displacement_along_slope_m']<0)
            ck('gravity_acceleration_order_of_magnitude',abs(m['mean_acceleration_m_s2']/m['rolling_prediction_m_s2']-1)<th['acceleration_relative_error'])
        results[path.name]={'parameters':p,'metrics':m,'checks':checks}
        for key,val in checks.items():check(path.name+'/'+key,val)
        fig,axs=plt.subplots(4,2,figsize=(13,13),sharex=True)
        axs[0,0].plot(t,d['drive_cmd_nm'],label='drive command / wheel');axs[0,0].plot(t,d['brake_cmd_nm'],label='brake magnitude / wheel')
        for w in W:axs[0,0].plot(t,d[w+'_tau'],alpha=.6,label=w+' applied')
        axs[0,0].set_ylabel('Torque (Nm)')
        axs[0,1].plot(t,d['vx_body'],label='chassis longitudinal');axs[0,1].plot(t,d['com_v_long'],label='whole COM along road');axs[0,1].set_ylabel('Actual velocity (m/s)')
        axs[1,0].plot(t,d['ax_body'],label='chassis');axs[1,0].plot(t,d['com_a_long'],label='whole COM');axs[1,0].set_ylabel('Acceleration (m/s²)')
        for k in ('roll','pitch','yaw'):axs[1,1].plot(t,np.rad2deg(d[k]),label=k)
        axs[1,1].set_ylabel('Attitude (degree)')
        for w in W:axs[2,0].plot(t,d[w+'_clearance'],label=w)
        axs[2,0].set_ylabel('Wheel-plane clearance (m)')
        for w in W:axs[2,1].plot(t,d[w+'_normal_N'],label=w)
        axs[2,1].set_ylabel('Normal contact force (N)')
        axs[3,0].plot(t,d['x'],label='world x');axs[3,0].plot(t,d['y'],label='world y');axs[3,0].plot(t,d['z'],label='world z');axs[3,0].set_ylabel('Chassis position (m)')
        axs[3,1].plot(t,d['net_external_long_N'],label='contact + gravity');axs[3,1].plot(t,p['total_mass_kg']*d['com_a_long'],label='M * COM acceleration');axs[3,1].set_ylabel('Net longitudinal force (N)')
        for ax in axs.flat:ax.grid(alpha=.3);ax.legend(fontsize=7);ax.set_xlabel('Simulation time (s)')
        if test=='rest':
            axs[0,1].plot(t,d['vz_world'],label='vertical');axs[0,1].legend(fontsize=7)
            axs[1,0].plot(t,d['az_world'],label='vertical');axs[1,0].legend(fontsize=7)
        fig.suptitle(f'{test}: {path.name} | total mass {p["total_mass_kg"]} kg | slope {p["slope_deg"]} deg\nRaw 1 kHz data; initial impact retained; no smoothing')
        fig.tight_layout();fig.savefig(path/'curves.png',dpi=145);fig.savefig(path/'curves.pdf');plt.close(fig)
    if test=='mass':
        low=results['baseline']['metrics'];high=results['heavy']['metrics']
        check('heavier_accelerates_less',high['mean_acceleration_m_s2']<low['mean_acceleration_m_s2'])
        actual=low['mean_acceleration_m_s2']/high['mean_acceleration_m_s2']
        prediction=results['heavy']['parameters']['effective_rolling_mass_kg']/results['baseline']['parameters']['effective_rolling_mass_kg']
        check('ratio_accounts_for_wheel_inertia',abs(actual/prediction-1)<th['acceleration_relative_error'])
        fig,axs=plt.subplots(2,2,figsize=(11,8),sharex=True)
        for name,(d,p) in cases.items():
            label=f'{name}: chassis={p["chassis_mass_kg"]}kg, total={p["total_mass_kg"]}kg'
            for ax,key in zip(axs.flat,['vx_body','com_a_long','net_external_long_N','total_normal_N']):ax.plot(d['t'],d[key],label=label)
        for ax,label in zip(axs.flat,['Speed (m/s)','COM acceleration (m/s²)','Actual net longitudinal force (N)','Normal load (N)']):ax.set_ylabel(label);ax.set_xlabel('Simulation time (s)');ax.legend(fontsize=8);ax.grid(alpha=.3)
        fig.suptitle('Same wheel torque; measured net force is not assumed identical');fig.tight_layout();fig.savefig(root/'comparison.png',dpi=150);fig.savefig(root/'comparison.pdf');plt.close(fig)
    status='PASS' if all(all_checks.values()) else 'FAIL'
    report={'test':test,'status':status,'checks':all_checks,'cases':results,'thresholds':th}
    (root/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    failures=[k for k,v in all_checks.items() if not v]
    text=f'# {test}: {status}\n\n'
    text+='通过所配置的基本工程阈值，不代表真实轮胎/土壤已标定。\n\n' if status=='PASS' else '未通过项：'+', '.join(failures)+'。停止后续测试，保留原始日志与参数。\n\n'
    text+='数据：每个case的 raw.csv（物理步原始值）、commands.csv（已确认指令区间）、timeseries.csv（合并指令与派生量）、curves.png/pdf、parameters.json 和 server.log。\n\n'
    text+='加速度为物理速度的一阶后向差分，第一行无前一帧，保留NaN；不平滑冲击峰值。轮胎接触力选取朝路面外侧的压缩力方向，并保留raw_fx/fy/fz；只有接触力与整车质心动量检查通过，才使用有符号纵向力解释结果。\n\n'
    for name,result in results.items():text+=f'## {name}\n\n```json\n'+json.dumps(result['metrics'],ensure_ascii=False,indent=2)+'\n```\n\n'
    if test=='mass':text+='质量改变的是车身：20→40 kg；车轮各1 kg不变，整车24→44 kg。车身本地质心不变，惯量同比缩放；整车质心和关于新质心的惯量见parameters.json。相同轮端扭矩不等于完全相同净牵引力，按实际接触力与M·a核对；解析参照包含车轮转动惯量。\n'
    if test=='braking':text+='制动指令是固定幅值上限，实际扭矩为 -b*tanh(omega/0.5)，接近零轮速时变小；这是现有平滑耗散制动，不是停车锁。\n'
    if test=='slope':text+='恒定5°坡，车头沿上坡方向，初始姿态与坡面对齐；零驱动、零制动。下滑/后退是本工况预期结果，不判为模型失败。\n'
    text+='\n异常诊断：先查时间戳/缺失数据和扭矩匹配，再查四轮接触、穿透、姿态、滑移，最后比较接触力与动量。不得仅凭轮端扭矩换算的F=tau/r宣称实际受力。\n'
    (root/'REPORT.md').write_text(text)
if __name__=='__main__':main(sys.argv[1],pathlib.Path(sys.argv[2]))
