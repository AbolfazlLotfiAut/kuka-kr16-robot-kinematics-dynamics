clc; clear; close all;
startup_rvc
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
syms t1 t2 t3 t4 t5 t6 
assumeAlso(t1,'real')
assumeAlso(t2,'real')
assumeAlso(t3,'real')
assumeAlso(t4,'real')
assumeAlso(t5,'real')
assumeAlso(t6,'real')

theta=[0,t1 ,t2 ,t3 ,t4 ,t5 ,t6 ,0]
% for i=1:1:6
%     theta(i+1)=input('Theta i (rad)');  %recive Theta
% end
 T=robot.fkine(theta)  %build bTend
J = tr2jac(T);
% robot.plot(theta,'scale',1)
% robot.teach(theta)
 for i=1:36
                 [coef , eq] = coeffs(J(i));
                    roundcoef = round(coef,3);
                 J(i) = dot(roundcoef,eq);
                 i
 end 
 J=simplify(J)