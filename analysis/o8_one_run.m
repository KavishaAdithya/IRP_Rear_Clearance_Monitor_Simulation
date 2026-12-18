function [row, out] = o8_one_run(p, c, i)
% o8_one_run  Step 10 (O8): O6 run i (layers on, realistic sensors) with the
%   stress cell c switched on (o8_apply). Scored exactly like 9c (o6_one_run,
%   score_run, D18), plus the cell label. Paired with 9c run i by its seed.
dr = o6_draw(p, i);
dr = o8_apply(p, dr, c, i);
[row, out] = o6_one_run(p, i, dr);
row.cell = c.name;  row.cond = c.cond;  row.val = c.val;
row.v0_kmh = 3.6 * dr.v0;  row.paint = dr.sr.paint_refl;
end
