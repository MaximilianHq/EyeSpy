k = 200; %mm
a =@(y,z) atan2d(z,y);
h =@(y,z) sqrt(y^2+z^2);
b =@(y,z) acosd(h(y,z)/(2*k));
r =@(x,y) sqrt(x^2+y^2);
s1 =@(x,y,z) (x==0 && y==0)*90 + (x~=0 || y~=0)*atan2d(y,x);
s2 =@(x,y,z) a(y,z)+b(y,z);
s3 =@(x,y,z) 90-2*b(y,z);
s4 =@(ss1,ss2,ss3) 180-ss2-ss3;

pos = [200 200 250];
R = r(pos(1), pos(2))
S1 = s1(pos(1),pos(2),pos(3))
S2 = s2(pos(1),R,pos(3))
S3 = s3(pos(1),R,pos(3)),
S4 = s4(S1,S2,S3)