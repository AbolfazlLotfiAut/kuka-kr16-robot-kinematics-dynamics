clc; clear; close all;
% startup_rvc
global robot

%          th d  a  alpha
 L(1)=Link([0 675 0 0],'modified') %DH parameter
L(2)=Link([0 0 0  0],'modified')
L(3)=Link([0 0 260 -pi/2],'modified')
L(4)=Link([0 0 680 0],'modified')
L(5)=Link([0 670 0 -pi/2],'modified')
L(6)=Link([0 0 0 pi/2],'modified')
L(7)=Link([0 0 0 -pi/2],'modified')
L(8)=Link([0 158 0 0],'modified')
robot= SerialLink(L,'name','Kuka') %make robot
L(1).qlim=[0] %limitation
L(2).qlim=[-1.027778*pi,1.027778*pi] %limitation Joint1
L(3).qlim=[-0.86111*pi,0.19444*pi] %limitation Joint2
L(4).qlim=[-0.72222*pi,0.86111*pi] %limitation Joint3
L(5).qlim=[-1.94444*pi,1.94444*pi] %limitation Joint4
L(6).qlim=[-0.72222*pi,-0.72222*pi] %limitation Joint5
L(7).qlim=[-1.94444*pi,1.94444*pi] %limitation Joint6
L(8).qlim=[0] %limitation

anim=Animate('movie.mp4')
M=60
Q0=[-1 0 0]
QF=[0,0,0]
q=jtraj(Q0,QF,M)
QQ=zeros(1,8)
for i=1:1:60
    QQ(1,2:4)=q(i);
robot.plot(QQ);
anim.add();
end
M=60
QF=[-1 0 0]
Q0=[0,0,0]
q=jtraj(Q0,QF,M)
QQ=zeros(1,8)
for i=1:1:60
    QQ(1,2:4)=q(i);
robot.plot(QQ);
anim.add();

end
anim.close();