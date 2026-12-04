function [state, f] = truck_kinematics(state, ds, p)
% truck_kinematics  One time step of the reversing motion. Inputs: state (x, y,
%   psi, gamma), ds = distance reversed this step [m], p. Outputs: new state and
%   the drift factor f [m sideways per m reversed].

% Drift factor (CA2 section 6.1). psi and gamma are held constant in O1.
f = sin(state.psi) + (p.veh.L3 / p.veh.L2) * sin(state.gamma);

% Reversing moves the rear towards the platform (x falls) and,
% for positive f, towards the wall (y falls).
state.x = state.x - ds;
state.y = state.y - f * ds;
end
