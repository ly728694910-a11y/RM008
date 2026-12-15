function [maxError,angles] = LeftLegAnimation(exportGif)
% LeftLegAnimation 播放左腿运动，LeftLegAnimation(true) 同时生成 GIF。
% 单位 mm，+X 向右，+Y 向下。复用项目的正解和逆解函数。
if nargin < 1, exportGif = false; end
folder = fileparts(mfilename('fullpath'));
gifPath = fullfile(folder,'LeftLegAnimation.gif');
x = linspace(-10,118,128);
y = 240 + 40*sin(2*pi*x/128);
angles = zeros(128,2);
for k=1:128
    ik = inverseKinematics(x(k),y(k));
    angles(k,:) = rad2deg([ik.alpha ik.beta]);
end
% 与固件相同的 80 ms 分段和 500 ms 起停斜坡。
T = 127*0.08 + 0.5;
t = linspace(0,T,161);
s = (t-0.25)/0.08;
s(t<0.5) = t(t<0.5).^2/0.08;
s(t>T-0.5) = 127-(T-t(t>T-0.5)).^2/0.08;
% 从机械启动位过渡一次，此后仅往返。alpha 使用连续的负角度。
angles(:,1) = angles(:,1)-360;
home=rad2deg([-2.657 -0.363]);
u=linspace(0,1,166)';
entry=home+(u.^2.*(3-2*u)).*(angles(1,:)-home);
s=[s 127-s(2:end)];
path=interp1(0:127,angles,s);
q=[entry(1:end-1,:);path];
first=size(entry,1);
t=[11*u(1:end-1)' 11+linspace(0,2*T,numel(s))];
p = zeros(numel(t),6);
for k=1:numel(t)
    fk = forwardKinematics(q(k,1),q(k,2));
    p(k,:) = [fk.xa fk.ya fk.xc fk.yc fk.x fk.y];
end
lengths = [hypot(p(:,1),p(:,2)),hypot(p(:,5)-p(:,1),p(:,6)-p(:,2)), ...
    hypot(p(:,5)-p(:,3),p(:,6)-p(:,4)),hypot(p(:,3)-150,p(:,4))];
assert(max(abs(lengths-[112.5 220 220 112.5]),[],'all')<1e-6);
ref = -10+128*s/127;
maxError = max(hypot(p(first:end,5)'-ref,p(first:end,6)'-(240+40*sin(2*pi*ref/128))));
navy=[0.09 0.17 0.27]; blue=[0.10 0.38 0.83]; teal=[0 0.55 0.48]; red=[0.90 0.29 0.12];
f=figure('Color','w','Name','左腿五连杆运动学','NumberTitle','off',...
    'Position',[80 70 960 650],'MenuBar','none','ToolBar','none');
font='Microsoft YaHei';
ax=axes(f,'Position',[.076 .135 .59 .75],'FontName',font,'FontSize',10,...
    'XColor',navy,'YColor',navy,'YDir','reverse','GridAlpha',.09);
hold(ax,'on'); axis(ax,'equal'); xlim(ax,[-150 300]); ylim(ax,[-75 332]);
grid(ax,'on'); xlabel(ax,'X  (mm)'); ylabel(ax,'Y  (mm)');
annotation(f,'textbox',[.055 .9 .9 .085],'String','左腿五连杆  /  足端轨迹仿真',...
    'FontName',font,'FontSize',18,'FontWeight','bold','Color',navy,'EdgeColor','none');
plot(ax,x,y,'--','Color',[.45 .50 .58],'LineWidth',2);
trail=plot(ax,nan,nan,'Color',red,'LineWidth',3);
plot(ax,[0 150],[0 0],'-','Color',navy,'LineWidth',6);
text(ax,75,-17,'150 mm','HorizontalAlignment','center','Color',navy);
text(ax,-5,-17,'O','FontWeight','bold');text(ax,150,-17,'B','FontWeight','bold');
a=plot(ax,nan,nan,'-o','Color',blue,'LineWidth',5,'MarkerSize',9,'MarkerFaceColor','w');
b=plot(ax,nan,nan,'-o','Color',teal,'LineWidth',5,'MarkerSize',9,'MarkerFaceColor','w');
foot=plot(ax,nan,nan,'o','MarkerSize',12,'MarkerEdgeColor','w','MarkerFaceColor',red,'LineWidth',2);
panel=axes(f,'Position',[.695 .125 .29 .76],'Visible','off','XLim',[0 1],'YLim',[0 1]);
label=@(yy,str,col,sz) text(panel,.02,yy,str,'Color',col,'FontName',font,'FontSize',sz,'Interpreter','none');
label(.95,'关节角度',navy,14);
qa=label(.85,'',blue,13); qb=label(.76,'',teal,13);
label(.63,'足端位置 P',navy,14); xy=label(.54,'',red,12);
label(.41,'连杆长度  /  mm',navy,14);
label(.32,'L1 = L4     112.5',navy,12);label(.24,'L2 = L3     220',navy,12);
label(.16,'L5               150',navy,12);
clockLabel=label(.025,'',navy,12);
annotation(f,'textbox',[.09 .006 .85 .05],'String','灰色虚线  目标轨迹      橙色实线  正解足迹      蓝色  2 号支链      绿色  1 号支链',...
    'FontName',font,'FontSize',10,'Color',navy,'EdgeColor','none');
plot(ax,p(1:first,5),p(1:first,6),':','Color',[.52 .58 .67]);
startFrame=1;
while isgraphics(f)
timer=tic;
for k=startFrame:numel(t)
    if ~isgraphics(f), return; end
    set(a,'XData',[0 p(k,1) p(k,5)],'YData',[0 p(k,2) p(k,6)]);
    set(b,'XData',[150 p(k,3) p(k,5)],'YData',[0 p(k,4) p(k,6)]);
    set(foot,'XData',p(k,5),'YData',p(k,6));
    set(trail,'XData',p(1:k,5),'YData',p(1:k,6));
    qa.String=sprintf('2 号   α    %6.2f°',q(k,1));
    qb.String=sprintf('1 号   β    %6.2f°',q(k,2));
    xy.String=sprintf('(%6.1f, %6.1f) mm',p(k,5:6));
        if k<first, mode='启动过渡'; elseif t(k)<=11+T, mode='正向'; else, mode='反向'; end
    clockLabel.String=sprintf('%s   %.2f s',mode,t(k));
    if ~exportGif, pause(max(0,t(k)-t(startFrame)-toc(timer))); end
    drawnow;
    if exportGif
        img=getframe(f);
        if k==first+80, imwrite(img.cdata,fullfile(folder,'LeftLegPreview.png')); end
        [idx,map]=rgb2ind(img.cdata,256,'nodither');
        delay = (round(k*T*100/160)-round((k-1)*T*100/160))/100;
        if k==1
            imwrite(idx,map,gifPath,'gif','DelayTime',delay);
        else
            if k==numel(t), delay=1; end
            imwrite(idx,map,gifPath,'gif','WriteMode','append','DelayTime',delay);
        end
    end
end
if exportGif, break; end
startFrame=first;
end
end
