function [M,b] = arm4_terms(q,qd,p)
% Exact translation of A2 dynamics.py; physical p values FROM FILE.
% All dimensions, indices, zeros and arithmetic factors below COMPUTED.
m=p(1:3); c=p(4:6); I=reshape(p(7:15),3,3);
old=m(3); m(3)=old+p(19);
cold=c(3); c(3)=(old*cold+p(19)*p(44))/m(3);
I(3,2:3)=I(3,2:3)+old*(cold-c(3))^2+p(19)*(p(44)-c(3))^2;
coeff=[c(1),0,0;p(20),c(2),0;p(20),p(21),c(3)];
P=tril(ones(3)); theta=cumsum(q(2:4)); omega=cumsum(qd(2:4));
x=coeff.*cos(theta)'; z=coeff.*sin(theta)';
r=sum(x,2); dr=-z*P; dh=x*P;
M=eye(4)*p(17);
M(1,1)=M(1,1)+sum(m.*r.^2)+sum(I(:,1).*sin(theta).^2+I(:,3).*cos(theta).^2)+p(16);
M(2:4,2:4)=M(2:4,2:4)+dr'*(m.*dr)+dh'*(m.*dh)+P'*(I(:,2).*P);
grad=2*(m.*r)'*dr+((I(:,1)-I(:,3)).*sin(2*theta))'*P;
b=zeros(4,1); b(1)=(grad*qd(2:4))*qd(1);
b(2:4)=dr'*(m.*(-x*(omega.^2)))+dh'*(m.*(p(18)-z*(omega.^2)))-grad'*qd(1)^2/2;
end
