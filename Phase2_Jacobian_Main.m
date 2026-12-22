
clear
close all
theta=zeros(1,8);

 %in below loop get Joint patameter from user
 for i=1:1:6

     theta(i+1)=round(input('Enter teta i'),4);
 
 end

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
  X(i+1)=round(W(1,4)); %for draw robot
  Y(i+1)=round(W(2,4)); %for draw robot
  Z(i+1)=round(W(3,4)); %for draw robot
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

Jend=[Jvend;Jw] % 0Jend
J6=eval([Jv6;Jw]) % 0J6
deter=simplify(det(Jend))  %find determinan  of jacobian matrix
if round(deter,4)==0  %find if is it singular
    display('jacobian is singular')
end
  plot3(X,Y,Z,'o',X,Y,Z,'linewidth',3) %plot robot
  grid on
  xlabel('X(mm)');
  ylabel('Y(mm)');
  zlabel('Z(mm)');
  title('Third test point theta(pi/4 -pi/2 0 0 pi/4 0) ');
  Tend=round(W,3)