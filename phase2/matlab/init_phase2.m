%INIT_PHASE2  Load the Phase 2 parameters into the base workspace.
%   Called by the model's PreLoadFcn and at the top of every Phase 2 script.
%   Edit phase2_params.m to change the design values.
P_init__ = phase2_params();
fn_init__ = fieldnames(P_init__);
for k_init__ = 1:numel(fn_init__)
    assignin('base', fn_init__{k_init__}, P_init__.(fn_init__{k_init__}));
end
% default reference: the performance-matrix sequence 0->45->90->180->30
[ref_data_init__, t_steps_init__] = perf_reference(P_init__.Ts, 3, 0.1);
assignin('base', 'ref_data', ref_data_init__);
assignin('base', 't_stop', t_steps_init__(end) + 3);
clear P_init__ fn_init__ k_init__ ref_data_init__ t_steps_init__
