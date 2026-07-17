% FILE: yaw_dynamics.m
% DESCRIPTION:云台Yaw轴的连续时间非线性动力学模型定义
% 状态变量 (State, x):
%   omega : 云台 Yaw 轴的实际角速度 (rad/s)
%
% 输入变量 (Input, u):
%   control_signal : DM4310接收的控制指令 (控制电流值)
%
% 模型参数 (Parameters):
%   J  - 转动惯量 (Moment of Inertia) [kg*m^2]
%   B  - 粘滞摩擦系数 (Viscous Damping Coefficient) [N*m/(rad/s)]
%   Tc - 库仑摩擦力矩幅值 (Coulomb Friction Torque) [N*m]
%   Ku - 扭矩常数/系统增益 (Torque Constant) [N*m / Input_Unit]
%
% 输出变量:
%   dx - 状态的导数 (角加速度 dw/dt)
%   y  - 系统的测量输出 (此处直接输出角速度 w)
%
% 注意事项:
%   为了避免 ODE 求解器在速度过零时产生奇点，
%   库仑摩擦的 sign() 符号函数被 tanh() 函数所替代。
function [dx, y] = yaw_dynamics(t, x, u, J, B, Tc, Ku, varargin)

%% 1. 状态与输入解析
omega = x(1);            % 当前时刻的角速度
control_signal = u(1);   % 当前时刻的控制指令

% 初始化状态导数向量 (1维)
dx = zeros(1, 1); 

%% 2. 非线性摩擦力建模
% 平滑系数，值越大 tanh 越接近理想的 sign(x) 阶跃函数，但过大易导致刚性微分方程求解困难
k_smooth = 100; 

% 库仑摩擦力矩
% 物理意义: 一种大小恒定、方向始终与运动方向相反的摩擦力
coulomb_friction = Tc * tanh(omega * k_smooth);

%% 3. 动力学方程计算
% 计算作用在电机轴上的合外力矩
% T_net = T_motor - T_viscous - T_coulomb
torque_net = (Ku * control_signal) - (B * omega) - coulomb_friction;

% 状态方程: 基于牛顿第二定律 (T = J * alpha)
% dw/dt = T_net / J
dx(1) = (1 / J) * torque_net;

%% 4. 观测输出方程
% 定义传感器能测量到的物理量。此处假设陀螺仪能直接且完美地测量速度。
y = omega; 

end