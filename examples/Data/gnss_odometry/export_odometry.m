function export_odometry(toolkit, outputDir)
% Export a two-minute single-rover excerpt using Suzuki's MatRTKLIB.
addpath(toolkit);
data = fullfile(toolkit, 'examples', 'data', 'kinematic');
nav = gt.Gnav(fullfile(data, 'base.nav'));
obs = gt.Gobs(fullfile(data, 'rover_1Hz.obs'));
spp = gt.Gsol(fullfile(data, 'rover_1Hz_spp.pos'));
reference = gt.Gsol(fullfile(data, 'reference_1Hz.pos'));
start = round(obs.time.tow(1));
indices = find(round(obs.time.tow) >= start & round(obs.time.tow) < start+120);
obs = obs.select(indices, find(obs.sys == gt.C.SYS.SYS_GPS));
t = round(obs.time.tow);
seed = interp1(round(spp.time.tow), spp.pos.xyz, t, 'linear');
truth = interp1(round(reference.time.tow), reference.pos.xyz, t, 'linear');
sat = gt.Gsat(obs, nav);
sat.setRcvPos(gt.Gpos(seed, 'xyz'));
res = obs.residuals(sat);
% Record every available GPS L1 observation, even when LLI is set.
valid = isfinite(res.L1.resLc) & isfinite(obs.L1.P) & isfinite(sat.el);
[epoch, prnIndex] = find(valid);
index = sub2ind(size(valid), epoch, prnIndex);
lli = obs.L1.I(index); lli(isnan(lli)) = 0;
% Geometry-free phase for dual-frequency slip detection, where available.
gf = obs.L1.L.*obs.L1.lam - obs.L2.L.*obs.L2.lam;
rows = table(epoch-1, obs.prn(prnIndex)', sat.x(index), sat.y(index), sat.z(index), ...
    sat.dts(index)/gt.C.CLIGHT, obs.L1.P(index), obs.L1.L(index), ...
    sat.ionL1(index), sat.trp(index), sat.el(index), obs.L1.S(index), lli, ...
    gf(index), sat.ex(index), sat.ey(index), sat.ez(index), ...
    res.L1.resLc(index), res.L1.resPc(index), sat.svh(index), ...
    'VariableNames', {'epoch','prn','sat_x','sat_y','sat_z','sat_clock_s','pseudorange_m', ...
    'phase_cycles','iono_m','tropo_m','elevation_deg','snr_dbhz','lli', ...
    'geometry_free_m','los_x','los_y','los_z','phase_residual_m','code_residual_m','health'});
writetable(rows, fullfile(outputDir, 'observations.csv'));
epochs = array2table([(0:obs.n-1)', obs.time.tow, seed, truth], ...
    'VariableNames', {'epoch','gps_tow_s','seed_x','seed_y','seed_z','truth_x','truth_y','truth_z'});
writetable(epochs, fullfile(outputDir, 'epochs.csv'));
fprintf('%d epochs, %d GPS L1 observations\n',obs.n,height(rows));
end
