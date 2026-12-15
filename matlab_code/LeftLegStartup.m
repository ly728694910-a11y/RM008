function P = LeftLegStartup()
% 左腿初始关节角，弧度。输入已经是关节角，无需再扣减偏置。
alpha=-2.657;
beta=-0.363;
q=forwardKinematics(rad2deg(alpha),rad2deg(beta));
P=[q.x q.y];
assert(max(abs([hypot(q.xa,q.ya),hypot(q.xc-150,q.yc), ...
    hypot(q.x-q.xa,q.y-q.ya),hypot(q.x-q.xc,q.y-q.yc)]-[112.5 112.5 220 220]))<1e-6);
ink=[.10 .18 .29]; blue=[.11 .37 .80]; green=[0 .5 .43]; orange=[.88 .30 .08];
f=figure('Color','w','Position',[70 80 1050 575],'Name','左腿启动姿态','NumberTitle','off');
ax=axes(f,'Position',[.025 .035 .95 .93],'Visible','off','YDir','reverse');
hold(ax,'on'); axis(ax,'equal'); xlim(ax,[-150 305]); ylim(ax,[-114 122]);
txt=@(x,y,s,c,n) text(ax,x,y,s,'FontName','Microsoft YaHei','Color',c,'FontSize',n,'HorizontalAlignment','center','Interpreter','none');
plot(ax,[0 0],[-114 122],'w.','MarkerSize',1);
txt(77,-100,'左腿五连杆  |  启动姿态',ink,21);
txt(77,-80,'长度单位 mm     ·     +X 向右，+Y 向下     ·     两关节均从 +X 量角',ink,11);
plot(ax,[-138 293],[-68 -68],'Color',[.83 .87 .91]);
plot(ax,[150 290],[0 0],'--','Color',[.55 .61 .67]);
plot(ax,[0 150],[0 0],'-','Color',ink,'LineWidth',6);
txt(75,-10,'L5 = 150',ink,12);
plot(ax,[0 q.xa q.x],[0 q.ya q.y],'-','Color',blue,'LineWidth',5);
plot(ax,[150 q.xc q.x],[0 q.yc q.y],'-','Color',green,'LineWidth',5);
arc(alpha,0,29,blue);arc(beta,150,49,green);
txt(0,-43,sprintf('α = %.2f°',rad2deg(alpha)),blue,14);
txt(151,-43,sprintf('β = %.2f°',rad2deg(beta)),green,14);
txt(24,13,'2 号电机  O',blue,13);txt(128,13,'1 号电机  B',green,13);
txt(-62,-49,'L1 = 112.5',blue,12);
txt(213,-42,'L4 = 112.5',green,12);
txt(-38,38,'L2 = 220',blue,12);txt(219,26,'L3 = 220',green,12);
txt(q.xa-12,q.ya,'A',ink,14);txt(q.xc+12,q.yc,'C',ink,14);
plot(ax,[0 150],[0 0],'o','MarkerSize',14,'MarkerFaceColor','w','MarkerEdgeColor',ink,'LineWidth',3);
plot(ax,[q.xa q.xc],[q.ya q.yc],'o','MarkerSize',10,'MarkerFaceColor','w','MarkerEdgeColor',ink,'LineWidth',2);
plot(ax,q.x,q.y,'o','MarkerSize',14,'MarkerFaceColor',orange,'MarkerEdgeColor','w','LineWidth',2);
txt(q.x,q.y+17,sprintf('足端 P  (%.2f, %.2f) mm',P),orange,14);
exportgraphics(f,fullfile(fileparts(mfilename('fullpath')),'LeftLegStartup.png'),'Resolution',155,'BackgroundColor','white');
    function arc(theta,x0,r,col)
        u=linspace(0,theta,100);
        plot(ax,x0+r*cos(u),r*sin(u),'Color',col,'LineWidth',1.8);
        t=theta-sign(theta)*4/r;
        quiver(ax,x0+r*cos(t),r*sin(t),r*(cos(theta)-cos(t)),r*(sin(theta)-sin(t)),0,'Color',col,'LineWidth',2,'MaxHeadSize',2);
    end
end
