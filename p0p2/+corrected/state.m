function e=state(q,ref)
% Actual and reference [m m rad] -> body error [m m rad].
e=[geometry.transform(ref(1:2),q,true) geometry.wrap(ref(3)-q(3))];
end
