function e=state(q,ref)
% Eq32 actual and reference [m m rad] -> literal error [m m rad].
e=[geometry.transform(ref(1:2)-q(1:2),[0 0 q(3)],false) geometry.wrap(ref(3)-q(3))];
end
