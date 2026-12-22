clc;
clear
close all

  syms theta [1 8]
theta1=0
theta8=0
theta(1)=0
theta(8)=0
 a=[0 0 260 680 0 0 0 0];%DH parameter
 d=[675 0 0 0 670 0 0 158];%DH parameter
 alpha=[0 0 -pi/2 0 -pi/2 pi/2 -pi/2 0];%DH parameter
W=eye(4);
for i=1:1:8
TT(:,:,i)=vpa([cos(theta(i)),         -sin(theta(i)),      0     , a(i);
    sin(theta(i))*cos(alpha(i)),cos(alpha(i))*cos(theta(i)),-sin(alpha(i)),-sin(alpha(i))*d(i);
   sin(theta(i))*sin(alpha(i)),sin(alpha(i))*cos(theta(i)),cos(alpha(i)),cos(alpha(i))*d(i);
   0   , 0,   0,   1],2); %make transformation for each frame

W=W*TT(:,:,i); %matrix product for finding bTend

 O(:,i)=W(1:3,4); %make jacobian matrix
 z(:,i)=W(1:3,3);  %make jacobian matrix
end
Oe=W(1:3,4);  %make jacobian matrix
Oe6=O(:,7);  %make jacobian matrix
for i=1:1:6   %make jacobian matrix Jv frame 6 to frame base
    q=z(:,i+1);
    p=O(:,i+1);
JJv(:,i)=cross(q,(Oe6-p));
 A=JJv(:,i);
for ii=1:1:3
    [C,T]=coeffs(A(ii));
    C=round(C,2);

    Jv6(ii,i)=simplify(dot(C,T));
end
end
for i=1:1:6  %make jacobian  matrix Jv frame End to frame base
    q=z(:,i+1);
    p=O(:,i+1);
JJv(:,i)=cross(q,(Oe-p));
 A=JJv(:,i);
for ii=1:1:3
    [C,T]=coeffs(A(ii));
    C=round(C,3);

    Jvend(ii,i)=simplify(dot(C,T));
end
end
for i=1:1:6  %make jacobian matrix Jw frame 6 or End to frame base
    JJw(:,i)=z(:,i+1);
  
 A=JJw(:,i);
for ii=1:1:3
    [C,T]=coeffs(A(ii));
    C=round(C,3);

    Jw(ii,i)=simplify(dot(C,T));
end
end
syms t1 t2 t3 t4 t5 t6 
theta2=t1;
theta3=t2;
theta4=t3;
theta5=t4;
theta6=t5;
theta7=t6;

Jend=eval([Jvend;Jw]) % 0Jend
J6=eval([Jv6;Jw]) % 0J6
deter=simplify(det(Jend))  %find determinan  of jacobian matrix
