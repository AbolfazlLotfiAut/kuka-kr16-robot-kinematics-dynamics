clc;
clear;
close all;

j=1
X=zeros(1,700);
Y=zeros(1,700);
Z=zeros(1,700);
syms theta [1 8]

a=[0 0 260 680 0 0 0 0];%DH parameter
 d=[675 0 0 0 670 0 0 155];%DH parameter
 alpha=[0 0 -pi/2 0 -pi/2 pi/2 -pi/2 0];%DH parameter
W=eye(4)
for i=1:1:7
TT(:,:,i)=vpa([cos(theta(i)),         -sin(theta(i)),      0     , a(i);
    sin(theta(i))*cos(alpha(i)),cos(alpha(i))*cos(theta(i)),-sin(alpha(i)),-sin(alpha(i))*d(i);
   sin(theta(i))*sin(alpha(i)),sin(alpha(i))*cos(theta(i)),cos(alpha(i)),cos(alpha(i))*d(i);
   0   , 0,   0,   1],2); %make transformation for each frame

W=W*TT(:,:,i); %matrix product for finding 0T6
end
W=subs(W,[theta1,theta6,theta5,theta7],[0,0,0,0]);
Tend=W;
%X,Y,Z of end effector
XX=Tend(13);
YY=Tend(14);
ZZ=Tend(15)
%% 


for theta2=-1*pi:0.1:1*pi
    j
    theta2
    for theta3=-0.8611*pi:0.1:0.1944
        for theta4=-0.7222*pi:0.1:0.8555
    
    
        X(j)=(eval(XX));
        Y(j)=(eval(YY));
        Z(j)=(eval(ZZ));
        j=j+1;
    
        end
    end
end
%%
figure
plot3(X,Y,Z)
%%

% figure
% plot(X,Y)
% figure
% plot(X,Z)
% figure
% plot(Y,Z)