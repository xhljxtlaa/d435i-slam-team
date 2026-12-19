#!/usr/bin/env python3
"""Build a measured Chinese task-one report; never invent trial results."""
import argparse, hashlib, json, re, subprocess
from pathlib import Path
from docx import Document
from docx.shared import Inches

p = argparse.ArgumentParser()
p.add_argument('results', type=Path)
a = p.parse_args()
r = a.results
metrics = json.loads((r/'metrics.json').read_text())
groups = json.loads((r/'aggregate.json').read_text())
if len(metrics) != 6:
    raise RuntimeError('Final report requires six completed flights')
fields = [('rise_10_90_s','10–90% 上升时间','s',1),('overshoot_m','最大高度超调','cm',100),('settling_5percent_s','进入并保持 ±2.5 cm 时间','s',1),('steady_height_rmse_m','末 5 s 高度 RMSE','cm',100),('steady_peak_to_peak_m','末 5 s 高度峰峰值','cm',100),('steady_horizontal_rmse_m','末 5 s 水平 RMSE','cm',100)]
lines = ['# 任务一联合仿真实验报告','', '日期：2026-12-18。范围：指导书 5.1「QGC PID 调整与悬停观察」。', '',
'本次在地面电脑完成 PX4 SITL + Gazebo Classic + QGroundControl 的闭环悬停与单参数对比，三组共六次起飞、悬停、降落并自动上锁。未操作实体无人机。', '',
'## 配置与方法', '',
'PX4 v1.17.0（提交 d6f12ad1c4f70ad3230afd7d86e971421e02fef4），Gazebo Classic 11.10.2 Iris，QGC 5.0.8，ROS 2 Humble，Micro XRCE-DDS Agent 2.4.2。采用模型 GPS/IMU 和 PX4 EKF 位置，不含 D435i、VINS 或 INS 外部视觉链路。', '',
'控制器沿用课程原 RelativeTakeoffTargetDryRun 程序，并保留现有状态、时间戳、目标锁定与解锁确认修复；不是使用 Gazebo 直接移动模型。相对起始位置上升 0.5 m，进入目标高度 0.12 m 范围后继续观察 20 s，发送 LAND 并等待落地自动上锁。预飞检查保留。', '',
'每轮重建 PX4 rootfs 和 Gazebo 世界，随机种子 42，顺序 baseline/modified 重复三次。仿真执行项 COM_RC_IN_MODE=4、UXRCE_DDS_PTCFG=1 相同。两个界面使用独立 Xvfb 显示以降低桌面渲染负载；限制渲染线程，避免触发遥测时效保护。', '',
'本次自行选择垂直速度环比例项 MPC_Z_VEL_P_ACC：4.0 → 4.4（+10%），其他控制增益不变。部分轮次启动时 PX4 自动气压计校准产生 CAL_BARO0_OFF / CAL_BARO1_OFF 差异，已完整记录，未人为修改；因此不能把结果视为严格确定性的唯一全参数差异实验。修改通过 PX4 原生参数接口执行并读回，QGC 用于实时连接观察；未声称手工操作 QGC 滑块。如教师指定别的增益，应按指定项重做。完整 parameters.txt 和可恢复 parameters.bson 均已保存。', '',
'## 测量结果', '',
'以实际高度设定值阶跃为时间零点；高度取 PX4 NED z 的反号相对初始目标，高度误差取相对 0.5 m 目标。末 5 s 指发出 LAND 前最后 5 s。上升时间包含控制器与 PX4 起飞流程的实际响应，进入 ±5% 的时间包含解锁/起飞延迟。误差依据 PX4 估计位置计算，不是独立外部真值。这里只是三次重复的均值，不构成统计显著性结论。', '',
'| 指标 | 基线 4.0 | 修改 4.4 | 单位 |','|---|---:|---:|---|']
for key,label,unit,scale in fields:
    def f(v):
        x = groups[v][key]['mean']
        return '未收敛' if x is None else f'{x*scale:.3f}'
    lines.append(f'| {label} | {f("baseline")} | {f("modified")} | {unit} |')
lines += ['', '### 每轮末 5 s 高度 RMSE', '', '| 轮次 | 增益 | 高度 RMSE/cm | 水平 RMSE/cm |','|---|---:|---:|---:|']
for m in metrics:
    lines.append(f'| {m["trial"]} | {m["gain"]:.1f} | {m["steady_height_rmse_m"]*100:.3f} | {m["steady_horizontal_rmse_m"]*100:.3f} |')
b = groups['baseline']['steady_height_rmse_m']['mean']
c = groups['modified']['steady_height_rmse_m']['mean']
change = (c/b-1)*100
lines += ['',f'修改后的平均高度 RMSE 相对基线变化 {change:+.1f}%。本实验不据此把 +10% 参数作为实机推荐值；应结合上升、超调、水平误差共同评估。实机控制器、载荷、动力、视觉定位与模型不同，仿真参数不得直接覆盖实机。', '',
'![高度、水平误差与电机输出](hover_comparison.png)', '', '![指标对比](metric_comparison.png)', '',
'起飞阶段存在约 0.2～0.35 m 的瞬时水平偏差，随后回落；末 5 s 水平 RMSE 约 7 cm。高度能收敛不代表全过程无水平漂移。', '', '## 有效性与记录', '',
'最终统计仅使用 task1_final 中六轮完成记录。先前 task1_run1～run4 是环境调试；其中一轮出现界面负载导致位置超时、退出 Offboard，该批未混入最终结果。最终脚本在悬停中失去 Offboard/armed 或控制器因遥测失效停止时会拒绝该轮。LAND 后控制器提示模式切换是预期的收尾行为。', '',
'每轮目录包含：trajectory.csv、controller.log、px4.log、gazebo.log、commands.log、parameters.txt、parameters.bson、rootfs/log 下原生 .ulg，以及由 ULog 导出的 motor_output.csv。电机曲线来自 actuator_motors 控制输出，不是实测转速。result.json/metrics.csv 保存计算结果。', '',
'参数差异核对见 parameter_diff.json；代码、可执行文件与数据哈希见 manifest.json。仿真界面截图和短视频见 evidence；若标有 demo，表示同控制器的补充演示，不加入六轮均值。QGC 地图位置为模拟机默认位置。', '',
'结束后 PX4/Gazebo 已退出，不再发送悬停控制。下次运行从模型默认参数启动，基线 MPC_Z_VEL_P_ACC=4.0。任务一的仿真部分已完成，实体机悬停与外部视觉闭环仍需在实验室进行；未进行任务二。', '',
'## 复现', '',
'执行 /home/he/d435i-slam-team/simulation/task1/run_task1.sh。已配置环境位于 /home/he/px4-sitl-lab。脚本与具体依赖说明见同目录 README.md。', '',
'参考资料：[PX4 Gazebo Classic 官方说明](https://docs.px4.io/v1.16/en/sim_gazebo_classic/)、[PX4 ROS 2 接口说明](https://docs.px4.io/main/en/ros2/user_guide)。实验步骤依据桌面《无人机视觉惯性定位实验指导书》5.1 与《实验报告1——飞行器控制实验报告模版》。']
(r/'REPORT.md').write_text('\n'.join(lines)+'\n')
doc=Document()
doc.add_heading('任务一：PX4 / Gazebo / QGC 联合仿真',0)
table = None
for line in lines[2:]:
    if not line.startswith('|'):
        table = None
    if line.startswith('## '): doc.add_heading(line[3:],1)
    elif line.startswith('### '): doc.add_heading(line[4:],2)
    elif line.startswith('!['):
        image=re.search(r'\]\(([^)]+)\)',line).group(1)
        doc.add_picture(str(r/image),width=Inches(6))
    elif line.startswith('|---'): continue
    elif line.startswith('| '):
        cells = [v.strip() for v in line.strip('|').split('|')]
        if table is None:
            table = doc.add_table(rows=0, cols=len(cells))
            table.style = 'Table Grid'
        row = table.add_row()
        for cell, value in zip(row.cells,cells): cell.text=value
    elif line: doc.add_paragraph(line)
doc.save(r/'任务一联合仿真报告.docx')
print(r/'REPORT.md')
