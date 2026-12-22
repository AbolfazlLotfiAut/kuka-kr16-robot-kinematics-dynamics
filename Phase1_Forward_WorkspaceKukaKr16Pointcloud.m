clc;
clear;
close all;

j=1
X=zeros(1,700000);
Y=zeros(1,700000);
Z=zeros(1,700000);
syms theta [1 8]

a=[0 0 260 680 0 0 0 0];%DH parameter
 d=[675 0 0 0 670 0 0 155];%DH parameter
 alpha=[0 0 -pi/2 0 -pi/2 pi/2 -pi/2 0];%DH parameter
W=eye(4)
for i=1:1:7
TT(:,:,i)=vpa([cos(theta(i)),         -sin(theta(i)),      0     , a(i);
    sin(theta(i))*cos(alpha(i)),cos(alpha(i))*cos(theta(i)),-sin(alpha(i)),-sin(alpha(i))*d(i);
   sin(theta(i))*sin(alpha(i)),sin(alpha(i))*cos(theta(i)),cos(alpha(i)),cos(alpha(i))*d(i);
   0   , 0,   0,   1],2) %make transformation for each frame

W=W*TT(:,:,i); %matrix product for finding 0T6
end
W=subs(W,[theta1,theta8],[0,0])
Tend=W
%X,Y,Z of end effector
XX=Tend(13) 
YY=Tend(14)
ZZ=Tend(15)
%% 
q1=linspace(-1.0278*pi,1.0278*pi,20);
q2=linspace(-0.8611*pi,0.1944*pi,20);
q3=linspace(-0.7222*pi,0.8555*pi,20);
q4=linspace(-1.9444*pi,1.9444*pi,10);
q5=linspace(-0.7222*pi,0.7222*pi,10);
q6=linspace(-1.9444*pi,1.9444*pi,10);
[theta2,theta3,theta4]=meshgrid(q1,q2,q3);
[theta5,theta6,theta7]=meshgrid(q4,q5,q6);
X=eval(XX(:));
Y=eval(YY(:));
Z=eval(ZZ(:));
X=reshape(X,[1,8000]);
Y=reshape(Y,[1,8000]);
Z=reshape(Z,[1,8000]);
S = repmat([1],numel(X),1);
s = S(:);
scatter3(X,Y,Z,s)
