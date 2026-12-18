function tests=testProtocol
% No input. Return MATLAB unit tests. All fixtures synthetic SI, rad, Offline.
tests=functiontests(localfunctions);
end
function setupOnce(t)
% TestCase -> temporary package path, no units.
t.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename("fullpath")))))
end

function testMap(~)
% TestCase -> assertions, m and cell indices.
rc=[1 1;3 5;2 4];
o=[2 -3 pi/2];
p=maps.convert(rc,.2,[3 5],o,true);
assert(norm(p(1,:)-[1.9 -2.9])<1e-12)
assert(isequal(maps.convert(p,.2,[3 5],o,false),rc))
end

function testBounds(t)
% TestCase -> assertions, m.
for x=[-eps 5]
    t.verifyError(@()maps.convert([x 0],1,[3 5],[0 0 0],false),'maps:bounds')
end
end

function testSE2(~)
% TestCase -> assertions, m and rad.
q=[1 2 pi/2]; P=[1 0;0 2;0 0];
p=geometry.transform(P,q,false);
assert(norm(p-[1 3;-1 2;1 2])<1e-12)
assert(norm(geometry.transform(p,q,true)-P)<1e-12)
assert(norm(geometry.wrap([pi -pi 4*pi])-[-pi -pi 0])<1e-12)
end

function testDrive(~)
% TestCase -> assertions, m/s rad/s and m.
for u=[1 0;0 1;-.3 -.7]'
    w=vehicle_model.drive(u',.1,.5,true);
    assert(norm(vehicle_model.drive(w,.1,.5,false)-u')<1e-12)
end
assert(isequal(vehicle_model.drive([1 0],.1,.5,true),[10 10]))
assert(isequal(vehicle_model.drive([0 1],.1,.5,true),[2.5 -2.5]))
assert(norm(vehicle_model.flow([0 0 0],[1 1],pi/2)-[1 1 pi/2])<1e-12)
end

function testInvalid(t)
% TestCase -> rejected nonfinite values and zero radius, SI.
t.verifyError(@()vehicle_model.drive([0 0],0,1,true),'MATLAB:assertion:failed')
t.verifyError(@()geometry.wrap(NaN),'MATLAB:assertion:failed')
t.verifyError(@()paper_literal.limits([Inf 0],[1 1]),'MATLAB:assertion:failed')
end

function testPolygon(~)
% TestCase -> assertions, m.
P=[-1 -1;1 -1;1 1;-1 1];
assert(isinf(collision.gap(P,{})))
assert(collision.gap(P,{P+[3 0]})==1)
assert(abs(collision.gap(P,{P+3})-sqrt(2))<1e-12)
assert(collision.gap(P,{P+2})==0&&collision.gap(P,{P+[2 0]})==0)
assert(collision.gap(P,{P/2})==0&&collision.gap(P,{P*2})==0)
assert(collision.gap(P.*[2 .2],{P.*[.2 2]})==0)
end

function testSweep(~)
% TestCase -> assertions, m rad.
P=[-1 -.1;1 -.1;1 .1;-1 .1];
O={P*.1+[0 .8]};
a=[0 0 0]; b=[0 0 pi];
assert(~collision.sweep(P,O,a,a,.05)&&~collision.sweep(P,O,b,b,.05))
[hit,~,d]=collision.sweep(P,O,a,b,.05);
assert(hit&&d==0)
assert(collision.sweep(P,O,a,[0 2 0],.05))
assert(~collision.sweep(P,O,a,[2 0 0],.05))
end

function test24(~)
% TestCase -> assertions, m and dimensionless weight.
edges=[0 0 2 0;0 6 5 6];
assert(paper_literal.score(1,[1 0],[4 0],.8,edges)==4)
assert(abs(paper_literal.score(1,[5 4],[5 4],.8,edges)-2.6)<1e-12)
assert(paper_literal.score(0,[5 4],[5 4],1,edges(1,:))==5)
assert(corrected.edge(2,0,1,1)==4&&corrected.edge(2,1,1,1)<4)
end

function test32_33(~)
% TestCase -> assertions, m rad s.
q=[0 0 pi/2]; r=[1 0 pi];
e=paper_literal.state(q,r);
assert(norm(e-[0 1 pi/2])<1e-12)
assert(norm(corrected.state(q,r)-[0 -1 pi/2])<1e-12)
assert(norm(paper_literal.step(e,[2 -1],.1)-[0 1.2 pi/2-.1])<1e-12)
z=[0 0 0]; u=[1 .5];
assert(norm(paper_literal.step(z,u,.1))>0)
assert(norm(corrected.step(z,u,u,.1))==0)
end

function testMovingReference(~)
% TestCase -> central difference and local Euler errors, SI rad.
q=[1 -2 .7]; r=[3 1 -.4]; u=[-.3 .6]; ur=[.7 -.2];
exact=@(t)corrected.state(vehicle_model.flow(q,u,t),vehicle_model.flow(r,ur,t));
e=exact(0); h=1e-5;
[~,de]=corrected.step(e,u,ur,h);
err=norm(de-(exact(h)-exact(-h))/(2*h),Inf);
local=@(t)norm(corrected.step(e,u,ur,t)-exact(t));
ratio=local(.01)/local(.005);
fprintf('Proposed Offline FD max %.12g Euler ratio %.9g\n',err,ratio)
assert(err<1e-8&&abs(ratio-4)<.05)
end

function test34(t)
% TestCase -> dimensionless costs, synthetic normalized weights.
E=[1;2;3]*[1 0 0]; Q=eye(3); F=2*Q;
t.verifyError(@()paper_literal.cost(E,[4 5],Q,1,F),'paper:omegaN')
J=paper_literal.cost(E,[4 5 6],Q,1,F);
K=corrected.cost(E,[4 5],Q,1,F,0,2);
fprintf('Reproduced Offline literal %.0f Proposed Offline corrected %.0f\n',J,K)
assert(J==92&&K==64)
assert(corrected.cost(E,[4 5],Q,1,F,1,2)==69)
end

function test35(~)
% TestCase -> logical feasibility, SI rad.
U=[0 0;-1 1]; L=[1 1];
assert(paper_literal.limits(U,L)&&~paper_literal.limits(U*1.01,L))
ok=@(A,W,B)corrected.limits(U,L,A,.1,.5,W,B,1);
assert(ok(L,13,13)&&~ok(L,12,13)&&~ok(L,13,12))
assert(~ok([1 .9],13,13)&&~ok([.9 1],13,13))
end
