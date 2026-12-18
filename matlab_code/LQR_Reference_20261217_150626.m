function result = LQR_Reference_20261217_150626()
% 在 MATLAB 中按 F5 运行。需要 Control System Toolbox。
% 固定高度的线性倒立摆，复用 RM_008/matlab_code/wheel_control.m 的矩阵。
% 状态顺序为 [俯仰角 rad, 俯仰角速度 rad/s, 水平位移 m, 线速度 m/s]。
% 仅供参考模型仿真。未加入电机限流、通信延迟、噪声和腿部运动。

%% 可调试验条件
pitch0_deg = 5;              % 初始倾角，建议小角度
Ts = 0.005;                  % 控制周期 s
duration = 30;               % 仿真时长 s
x0 = [deg2rad(pitch0_deg); 0; 0; 0];
target = zeros(4,1);         % 直立，回到原位置并静止

%% 参考工程参数和连续模型
m = 6.25; M = 3.7;           % kg
h = 0.2156;                  % m，参考脚本另给出 0.13 和 0.085
I = m*h^2;                   % kg m^2
g = 9.8; r = 0.07;           % m/s^2，m
D = (M+m)*(m*h^2 + I) - m^2*h^2;
A = [0 1 0 0; ((M+m)*m*g*h)/D 0 0 0; 0 0 0 1; -(m^2*g*h^2)/D 0 0 0];
% B(4) 保留原脚本的减号，未对实物动力学进行辨识。
B = [0; -(m*h)/(D*r); 0; 1/((M+m)*r)-(m^2*h^2)/((M+m)*D*r)];
Q = diag([1 1 1 1]);
R = 1;
K = lqr(A,B,Q,R);

%% 连续 LQR 增益，在采样时刻更新控制量，周期内保持不变
E = expm([A B; zeros(1,5)]*Ts);
Ad = E(1:4,1:4);
Bd = E(1:4,5);
rho = max(abs(eig(Ad-Bd*K)));
assert(rho < 1,'采样闭环不稳定，请检查控制周期和增益。');
t = 0:Ts:duration;
X = zeros(4,numel(t));
X(:,1) = x0;
u = zeros(size(t));
for k = 1:numel(t)
    u(k) = -K*(X(:,k)-target);
    if k < numel(t)
        X(:,k+1) = Ad*X(:,k) + Bd*u(k);
    end
end
pitch = rad2deg(X(1,:));
fprintf('K = [% .6f % .6f % .6f % .6f]\n',K);
fprintf('闭环谱半径 %.8f，末端倾角 %.6f deg，末端位移 %.6f m\n',rho,pitch(end),X(3,end));
fprintf('峰值位移 %.4f m，峰值指令 %.4f N·m\n',max(abs(X(3,:))),max(abs(u)));

%% 响应曲线
fig = figure('Name','LQR 参考模型','Color','w','Position',[80 80 1080 680]);
layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(layout,sprintf('LQR 闭环响应    |    h = %.1f mm     初始倾角 %.1f°     %.0f Hz',h*1000,pitch0_deg,1/Ts));
values = [pitch; X(3,:); X(4,:); u];
names = {'机身俯仰角','水平位移','线速度','模型输入扭矩'};
units = {'角度 (°)','位移 (m)','速度 (m/s)','扭矩 (N·m)'};
colors = [0.09 0.32 0.69; 0 0.49 0.46; 0.42 0.27 0.69; 0.84 0.32 0.08];
for j = 1:4
    ax = nexttile(layout);
    plot(ax,t,values(j,:),'LineWidth',1.8,'Color',colors(j,:));
    yline(ax,0,'--','Color',[0.45 0.49 0.55]);
    grid(ax,'on'); xlim(ax,[0 t(end)]);
    title(ax,names{j}); xlabel(ax,'时间 (s)'); ylabel(ax,units{j});
end
result = struct('t',t,'X',X,'torque',u,'K',K,'rho',rho,'figure',fig);
end
