%% Script Unico di Benchmarking Automatico su Tutti i Modelli (benchmark_agents.m)
% Esegue in un'unica run il confronto simmetrico sui 4 benchmark da letteratura
% (generati da genera_benchmark_letteratura.m, 30 scenari ciascuno) per:
%   1. SAC_v5_lv1mod      (LiDAR SENZA terreno)
%   2. APF_3D_no_ground   (Baseline Khatib 1986, LiDAR SENZA terreno)
%   3. SAC_v6b_lv1mod2    (LiDAR CON terreno)
%   4. APF_3D_ground      (Baseline Khatib 1986, LiDAR CON terreno)
%
% I modelli sono raggruppati per modalità LiDAR (prima no_ground, poi ground)
% per minimizzare le ricompilazioni Simulink.
%
% Caratteristiche di efficienza e robustezza:
%   - Gestione RAM & I/O ottimizzata: i risultati dei 30 scenari di ciascuna
%     coppia (modello, categoria benchmark) vengono accumulati in RAM, scritti
%     in un'UNICA operazione su `benchmark_episodes.csv` al termine del 30°
%     scenario (esattamente 4 * num_modelli = 16 aperture file totali) e subito
%     liberati dalla RAM insieme ai dataset persistenti per evitare OOM.
%   - Fallback su errori runtime: se uno scenario fallisce con eccezione
%     Simulink/MATLAB, l'errore viene registrato con nome modello + dataset +
%     indice scenario e l'esecuzione prosegue automaticamente allo scenario successivo.
%   - Ripristino sicuro: lo script originale di `estrai_lidar_scan` dentro
%     SAC_RL_env.slx viene ripristinato automaticamente tramite `onCleanup`
%     (il file .slx su disco non viene mai modificato permanentemente).

clear eval_scenario_idx; clc; close all;

%% ========================================================================
%  1. CONFIGURAZIONE MODELLI E BENCHMARK
% =========================================================================
preserve_completed_models = true; % true = mantiene i modelli già completati con 0 errori nei CSV esistenti
force_rerun_models = ["APF_3D_no_ground", "APF_3D_ground"]; % forza il rieseguimento di specifici modelli (lascia strings(0,1) per nessuno)

this_dir  = fileparts(mfilename('fullpath'));
repo_root = fileparts(this_dir);
addpath(this_dir);
addpath(fullfile(this_dir, 'Datasets', 'Benchmark'));
addpath(fullfile(repo_root, 'versioni_agenti', 'agente_v5_lv1mod_v1'));
addpath(fullfile(repo_root, 'versioni_agenti', 'agente_v6_lv1mod2_v1'));

% Confronto simmetrico: SAC vs APF sia SENZA suolo che CON suolo nel LiDAR
% (raggruppati per modalità LiDAR per ridurre le ricompilazioni di Simulink)
modelli = {
    struct('label', 'SAC_v5_lv1mod',    'tipo', 'mat', 'file', 'saved_agent_v5_lv1mod_v1.mat',   'var', 'saved_agent', 'lidar_ground', false), ...
    struct('label', 'APF_3D_no_ground', 'tipo', 'apf', 'zero', false,                                                   'lidar_ground', false), ...
    struct('label', 'SAC_v6b_lv1mod2',  'tipo', 'mat', 'file', 'saved_agent_v6b_lv1mod2_v1.mat', 'var', 'saved_agent', 'lidar_ground', true),  ...
    struct('label', 'APF_3D_ground',    'tipo', 'apf', 'zero', false,                                                   'lidar_ground', true)
};

% Esclusivamente i 4 benchmark da letteratura (30 scenari ciascuno)
dataset_list = {
    'bench_urban_manhattan.mat', ...
    'bench_urban_dense.mat', ...
    'bench_dynamic_fast_5.mat', ...
    'bench_dynamic_fast_10.mat'
};

out_dir = fullfile(repo_root, 'reports agenti', 'benchmark_letteratura');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

episodes_csv_path = fullfile(out_dir, 'benchmark_episodes.csv');
summary_csv_path  = fullfile(out_dir, 'benchmark_summary.csv');
summary_md_path   = fullfile(out_dir, 'benchmark_summary.md');
failed_csv_path   = fullfile(out_dir, 'failed_scenarios.csv');

% Gestione ripresa intelligente: mantiene modelli già completati con 0 errori
% e rimuove eventuali vecchie righe dei modelli con errori prima di rieseguirli
completed_models = strings(0, 1);
preserved_summary_tbl = table();
episodes_csv_initialized = false;

if preserve_completed_models && isfile(episodes_csv_path) && isfile(summary_csv_path)
    prev_sum = readtable(summary_csv_path, 'TextType', 'string');
    prev_ep  = readtable(episodes_csv_path, 'TextType', 'string');
    if all(ismember({'Model', 'N_Errors'}, prev_sum.Properties.VariableNames))
        all_prev_models = unique(prev_sum.Model, 'stable');
        for k_m = 1:numel(all_prev_models)
            m_name = all_prev_models(k_m);
            sub_s = prev_sum(prev_sum.Model == m_name, :);
            if height(sub_s) == numel(dataset_list) && all(sub_s.N_Errors == 0) && ~ismember(m_name, force_rerun_models)
                completed_models(end+1, 1) = m_name; %#ok<AGROW>
            end
        end
    end
    if ~isempty(completed_models)
        fprintf('♻️  Ripresa attiva: mantenuti i modelli già completati senza errori: %s\n', ...
            strjoin(completed_models, ', '));
        kept_ep = prev_ep(ismember(prev_ep.Model, completed_models), :);
        writetable(kept_ep, episodes_csv_path, 'WriteMode', 'overwrite');
        episodes_csv_initialized = true;
        preserved_summary_tbl = prev_sum(ismember(prev_sum.Model, completed_models), :);
    else
        delete(episodes_csv_path);
    end
    clear prev_sum prev_ep kept_ep;
elseif isfile(episodes_csv_path)
    delete(episodes_csv_path);
end

%% ========================================================================
%  2. PREPARAZIONE SIMULINK & SALVATAGGIO SCRIPT LIDAR ORIGINALE
% =========================================================================
mdl = "SAC_RL_env";
load_system(mdl);

% Assicura logging della posizione reale e disabilita Display per velocità
pos_blk = mdl + "/pos_agente To File";
if get_param(pos_blk, 'Commented') == "on"
    set_param(pos_blk, 'Commented', 'off');
end
displayBlks = find_system(mdl, 'SearchDepth', 1, 'IncludeCommented', 'on', 'BlockType', 'Display');
for k = 1:numel(displayBlks)
    set_param(displayBlks{k}, 'Commented', 'on');
end

% Recupera il blocco MATLAB Function `estrai_lidar_scan` per commutare ground ON/OFF in RAM
[lidar_chart, orig_lidar_script] = get_lidar_chart(mdl);
cleanup_obj = onCleanup(@() restore_lidar_script(mdl, lidar_chart, orig_lidar_script));

Ts = 0.1;
assignin('base', 'Ts', Ts);
[obsInfo, actInfo, numObs, ~, actLimit] = get_obsInfo_actInfo();
simOpts = rlSimulationOptions('MaxSteps', 5500, 'NumSimulations', 1);
file_registro = fullfile(pwd, 'registro_morti_bench.txt');

%% ========================================================================
%  3. CICLO PRINCIPALE: 4 CONFIGURAZIONI x 4 BENCHMARK (16 FLUSH CSV TOTALI)
% =========================================================================
summary_rows     = [];
failed_log       = [];
csv_write_count  = 0;
prev_ground_mode = [];

for m = 1:numel(modelli)
    mc = modelli{m};
    if ismember(string(mc.label), completed_models)
        fprintf('\n⏭️  [%d/%d] SALTO %s (già completato senza errori nei CSV esistenti).\n', ...
            m, numel(modelli), mc.label);
        continue;
    end

    fprintf('\n=====================================================================\n');
    fprintf('  [%d/%d] MODELLO: %s (LiDAR ground = %s)\n', ...
        m, numel(modelli), mc.label, string(mc.lidar_ground));
    fprintf('=====================================================================\n');

    % Commuta lo script LiDAR solo quando cambia modalità (evita ricompilazioni inutili)
    if isempty(prev_ground_mode) || prev_ground_mode ~= mc.lidar_ground
        set_lidar_ground_mode(mdl, lidar_chart, orig_lidar_script, mc.lidar_ground);
        prev_ground_mode = mc.lidar_ground;
    end

    % Caricamento / istanziazione del modello corrente
    if strcmp(mc.tipo, 'mat')
        S = load(mc.file, mc.var);
        curr_agent = S.(mc.var);
        curr_agent.UseExplorationPolicy = false;
        clear S;
    else
        curr_agent = APFReactiveAgent(obsInfo, actInfo, actLimit, ...
            'SampleTime', Ts, 'ZeroActionMode', mc.zero);
    end
    assignin('base', 'agent', curr_agent);

    % Misura tempo medio di inferenza per step (500 chiamate)
    dummy_obs = {ones(1, numObs) * 0.5};
    for w = 1:10, getAction(curr_agent, dummy_obs); end
    t_inf_start = tic;
    n_inf_trials = 500;
    for w = 1:n_inf_trials
        getAction(curr_agent, dummy_obs);
    end
    inf_time_ms = (toc(t_inf_start) / n_inf_trials) * 1000.0;
    fprintf('  -> Tempo medio inferenza per step: %.3f ms\n', inf_time_ms);

    for d = 1:numel(dataset_list)
        ds_file = dataset_list{d};
        if exist(ds_file, 'file') ~= 2
            warning('Dataset non trovato: %s (esegui prima genera_benchmark_letteratura.m). Salto.', ds_file);
            continue;
        end

        [~, ds_name, ~] = fileparts(ds_file);
        fprintf('\n  --- [%s] Categoria %d/%d: %s ---\n', mc.label, d, numel(dataset_list), ds_name);

        % Carica SOLO il dataset corrente in RAM
        data_db = load(ds_file, 'scenari');
        scenari = data_db.scenari;
        clear data_db;
        N = numel(scenari);

        env = get_RL_env(obsInfo, actInfo, actLimit, ds_file, ds_file, true, file_registro);

        % Preallocazione buffer in RAM per gli N scenari della categoria corrente
        ep_rows = repmat(struct( ...
            'Model', string(mc.label), 'LidarGround', mc.lidar_ground, 'Dataset', string(ds_name), ...
            'ScenarioID', 0, 'Outcome', "", 'Steps', 0, 'Reward', NaN, ...
            'MinObsClearance_m', NaN, 'MinGroundClearance_m', NaN, ...
            'PathLength_m', NaN, 'RefLength_m', NaN, 'PathLengthRatio', NaN, ...
            'FlightTime_s', NaN, 'RefTime_s', NaN, 'TimeRatio', NaN, ...
            'MeanJerk_ms3', NaN, 'MeanActionNorm_m', NaN, 'TrackingRMSE_m', NaN, ...
            'ErrorMessage', ""), N, 1);

        for i = 1:N
            ep_rows(i).ScenarioID = i;
            rng(2);

            if isfile(file_registro)
                delete(file_registro);
            end
            if isfile('sim_pos_agente_1.mat')
                delete('sim_pos_agente_1.mat');
            end
            if isfile('sim_pos_agente.mat')
                delete('sim_pos_agente.mat');
            end

            try
                if isa(curr_agent, 'APFReactiveAgent')
                    curr_agent.resetStepCounter();
                end
                assignin('base', 'eval_scenario_idx', i);
                experience = sim(env, curr_agent, simOpts);

                outcome       = parse_single_outcome(file_registro);
                rwd_tot       = sum(experience.Reward.Data);
                n_steps       = length(experience.Reward.Data);
                act_norm_mean = extract_mean_action_norm(experience);

                if isfile('sim_pos_agente_1.mat')
                    pos_mat_file = 'sim_pos_agente_1.mat';
                else
                    pos_mat_file = 'sim_pos_agente.mat';
                end
                [pos_real, t_vec] = load_real_trajectory(pos_mat_file, Ts);
                sc = scenari(i);

                [d_min_obs, z_min] = compute_exact_clearances(pos_real, t_vec, sc.map.v, sc.dynamic_obstacles);
                [L_act, L_ref, T_act, T_ref, rmse_trk, mean_jerk] = compute_trajectory_metrics(pos_real, t_vec, sc.sim_pos_des);

                ep_rows(i).Outcome              = outcome;
                ep_rows(i).Steps                = n_steps;
                ep_rows(i).Reward               = rwd_tot;
                ep_rows(i).MinObsClearance_m    = d_min_obs;
                ep_rows(i).MinGroundClearance_m = z_min;
                ep_rows(i).PathLength_m         = L_act;
                ep_rows(i).RefLength_m          = L_ref;
                ep_rows(i).PathLengthRatio      = L_act / max(L_ref, 1e-6);
                ep_rows(i).FlightTime_s         = T_act;
                ep_rows(i).RefTime_s            = T_ref;
                ep_rows(i).TimeRatio            = T_act / max(T_ref, 1e-6);
                ep_rows(i).MeanJerk_ms3         = mean_jerk;
                ep_rows(i).MeanActionNorm_m     = act_norm_mean;
                ep_rows(i).TrackingRMSE_m       = rmse_trk;
                ep_rows(i).ErrorMessage         = "";

                fprintf('    Scen %2d/%2d | %-12s | d_min=%5.2fm | z_min=%5.2fm | L/Lref=%.2f | ||a||=%.2fm\n', ...
                    i, N, outcome, d_min_obs, z_min, ep_rows(i).PathLengthRatio, act_norm_mean);

                % Libera subito le variabili pesanti del singolo episodio
                clear experience pos_real t_vec sc;

            catch ME
                % FALLBACK: segnala modello + dataset + scenario fallito e prosegui
                err_msg = regexprep(string(ME.message), '[\r\n]+', ' | ');
                fprintf('    [FALLBACK ERRORE] Modello=%s | Dataset=%s | Scenario=%d/%d -> %s\n', ...
                    mc.label, ds_name, i, N, err_msg);

                ep_rows(i).Outcome      = "Error";
                ep_rows(i).ErrorMessage = err_msg;

                f_entry = struct('Model', string(mc.label), 'Dataset', string(ds_name), ...
                                 'ScenarioID', i, 'ErrorMessage', err_msg);
                failed_log = [failed_log; f_entry]; %#ok<AGROW>

                % Reset sicuro di FastRestart e variabili temporanee prima dello scenario successivo
                try set_param(mdl, 'FastRestart', 'off'); catch, end
                clear experience pos_real t_vec sc;
                continue;
            end
        end

        evalin('base', 'clear eval_scenario_idx');

        % === UNICA SCRITTURA CSV AL TERMINE DELLA CATEGORIA (4 * num_modelli aperture totali) ===
        ep_tbl = struct2table(ep_rows);
        if ~episodes_csv_initialized
            writetable(ep_tbl, episodes_csv_path, 'WriteMode', 'overwrite');
            episodes_csv_initialized = true;
        else
            writetable(ep_tbl, episodes_csv_path, 'WriteMode', 'append', 'WriteVariableNames', false);
        end
        csv_write_count = csv_write_count + 1;
        fprintf('  -> Flush CSV #%d completato (%d righe scritte in %s)\n', csv_write_count, N, episodes_csv_path);

        % Calcolo riga di sintesi (leggera) prima di liberare la RAM della categoria
        outcomes = [ep_rows.Outcome];
        is_succ  = outcomes == "Success";
        is_valid = outcomes ~= "Error";
        N_valid  = sum(is_valid);
        denom    = max(N_valid, 1);

        row = struct();
        row.Model               = string(mc.label);
        row.LidarGround         = mc.lidar_ground;
        row.Dataset             = string(ds_name);
        row.N_Total             = N;
        row.N_Errors            = sum(~is_valid);
        row.SuccessRate_pct     = 100 * sum(is_succ) / denom;
        row.CollisionRate_pct   = 100 * sum(outcomes == "Collision")   / denom;
        row.GroundCrashRate_pct = 100 * sum(outcomes == "GroundCrash") / denom;
        row.OutOfRouteRate_pct  = 100 * sum(outcomes == "OutOfRoute")  / denom;
        row.TimeoutRate_pct     = 100 * sum(outcomes == "Timeout")     / denom;
        row.IncompleteRate_pct  = 100 * sum(outcomes == "Incomplete")  / denom;

        row.Mean_dmin_m_succ    = safe_mean([ep_rows(is_succ).MinObsClearance_m]);
        row.Mean_zmin_m_succ    = safe_mean([ep_rows(is_succ).MinGroundClearance_m]);
        row.PathLenRatio_succ   = safe_mean([ep_rows(is_succ).PathLengthRatio]);
        row.FlightTime_s_succ   = safe_mean([ep_rows(is_succ).FlightTime_s]);
        row.TimeRatio_succ      = safe_mean([ep_rows(is_succ).TimeRatio]);
        row.MeanJerk_ms3_succ   = safe_mean([ep_rows(is_succ).MeanJerk_ms3]);
        row.MeanActionNorm_succ = safe_mean([ep_rows(is_succ).MeanActionNorm_m]);
        row.TrackingRMSE_m_succ = safe_mean([ep_rows(is_succ).TrackingRMSE_m]);
        row.InferenceTime_ms    = inf_time_ms;

        summary_rows = [summary_rows; row]; %#ok<AGROW>

        % === PULIZIA RAM AL TERMINE DELLA CATEGORIA (prevenzione OOM) ===
        clear ep_rows ep_tbl scenari env outcomes is_succ is_valid;
        clear get_RL_env; % libera anche DB_scenari e DB_scenari_eval persistenti
    end

    % Libera l'agente corrente dalla RAM prima di caricare il modello successivo
    clear curr_agent;
    evalin('base', 'clear agent');
end

%% ========================================================================
%  4. ESPORTAZIONE RIEPILOGO FINALE (CSV + MARKDOWN) E LOG FALLIMENTI
% =========================================================================
if ~isempty(summary_rows)
    new_sum_tbl = struct2table(summary_rows);
    if ~isempty(preserved_summary_tbl)
        % Garantisce tipo logico coerente per LidarGround prima della concatenazione
        preserved_summary_tbl.LidarGround = logical(preserved_summary_tbl.LidarGround);
        new_sum_tbl.LidarGround           = logical(new_sum_tbl.LidarGround);
        sum_tbl = [preserved_summary_tbl; new_sum_tbl];
    else
        sum_tbl = new_sum_tbl;
    end
elseif ~isempty(preserved_summary_tbl)
    sum_tbl = preserved_summary_tbl;
else
    sum_tbl = table();
end

if ~isempty(sum_tbl)
    % Riordina le righe secondo l'ordine canonico dei modelli e dei dataset
    model_order = string(cellfun(@(x) x.label, modelli, 'UniformOutput', false));
    ds_order    = string(cellfun(@(x) erase(x, '.mat'), dataset_list, 'UniformOutput', false));
    [~, m_idx]  = ismember(string(sum_tbl.Model), model_order);
    [~, d_idx]  = ismember(string(sum_tbl.Dataset), ds_order);
    [~, ord]    = sortrows([m_idx(:), d_idx(:)]);
    sum_tbl     = sum_tbl(ord, :);

    writetable(sum_tbl, summary_csv_path);
    export_markdown_summary(sum_tbl, summary_md_path);

    fprintf('\n=====================================================================\n');
    fprintf('  BENCHMARK COMPLETO TERMINATO! (Nuove scritture CSV episodi: %d)\n', csv_write_count);
    fprintf('  Episodi CSV:  %s\n', episodes_csv_path);
    fprintf('  Summary CSV:  %s\n', summary_csv_path);
    fprintf('  Summary MD:   %s\n', summary_md_path);
    fprintf('=====================================================================\n');
    disp(sum_tbl(:, {'Model','Dataset','N_Errors','SuccessRate_pct','CollisionRate_pct','GroundCrashRate_pct','Mean_dmin_m_succ','PathLenRatio_succ','MeanJerk_ms3_succ'}));
end

if ~isempty(failed_log)
    fail_tbl = struct2table(failed_log);
    writetable(fail_tbl, failed_csv_path);
    fprintf('\n⚠️  RIEPILOGO SCENARI FALLITI CON ERRORE RUNTIME (%d totali):\n', height(fail_tbl));
    disp(fail_tbl);
    fprintf('   Salvato log errori in: %s\n', failed_csv_path);
else
    if isfile(failed_csv_path)
        delete(failed_csv_path);
    end
    fprintf('\n✅ Nessun errore runtime rilevato su alcuno scenario.\n');
end

%% ========================================================================
%  FUNZIONI HELPER (LIDAR MODE & METRICHE)
% =========================================================================

function [chart, orig_script] = get_lidar_chart(mdl)
    rt = sfroot;
    target_path = char(mdl + "/State and Rays extractor/MATLAB Function");
    chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', target_path);
    if isempty(chart)
        error('Impossibile trovare il blocco MATLAB Function "%s" in %s.', target_path, mdl);
    end
    orig_script = chart.Script;
end

function set_lidar_ground_mode(mdl, chart, orig_script, enable_ground)
    try set_param(mdl, 'FastRestart', 'off'); catch, end
    if enable_ground
        chart.Script = orig_script;
    else
        % Disabilita l'intersezione con il piano del terreno senza alterare il file su disco
        target_line = 'downward_rays = dirs(3,:) < 0;';
        if ~contains(orig_script, target_line)
            error('Riga attesa "%s" non trovata in estrai_lidar_scan. Verifica SAC_RL_env.slx.', target_line);
        end
        chart.Script = strrep(orig_script, target_line, ...
            'downward_rays = false(1, num_rays); % [BENCHMARK AUTO: ground OFF]');
    end
end

function restore_lidar_script(mdl, chart, orig_script)
    try
        set_param(mdl, 'FastRestart', 'off');
        if ~isempty(chart) && isvalid(chart)
            chart.Script = orig_script;
        end
    catch
    end
end

function outcome = parse_single_outcome(log_file)
    outcome = "Incomplete";
    if ~isfile(log_file), return; end
    txt = fileread(log_file);
    if contains(txt, "TRAGUARDO RAGGIUNTO!")
        outcome = "Success";
    elseif contains(txt, "Collisione ostacolo")
        outcome = "Collision";
    elseif contains(txt, "Schianto a terra")
        outcome = "GroundCrash";
    elseif contains(txt, "Deviazione eccessiva")
        outcome = "OutOfRoute";
    elseif contains(txt, "Timeout")
        outcome = "Timeout";
    end
end

function [pos, t_vec] = load_real_trajectory(mat_file, Ts)
    pos = zeros(0, 3);
    t_vec = zeros(0, 1);
    if ~isfile(mat_file), return; end
    S = load(mat_file);
    if ~isfield(S, 'sim_pos_agente') || isempty(S.sim_pos_agente), return; end
    ts = S.sim_pos_agente;
    if ts.Length >= 2
        ts = getsamples(ts, 2:ts.Length);
    end
    raw = double(ts.Data);
    if ndims(raw) == 3 && size(raw, 1) == 1 && size(raw, 2) == 3
        pos = permute(raw, [3, 2, 1]);
    elseif ndims(raw) == 3 && size(raw, 1) == 3 && size(raw, 2) == 1
        pos = permute(raw, [3, 1, 2]);
    elseif ismatrix(raw) && size(raw, 2) == 3
        pos = raw;
    elseif ismatrix(raw) && size(raw, 1) == 3
        pos = raw';
    else
        pos = reshape(raw, [], 3);
    end
    t_vec = double(ts.Time(:));
    if numel(t_vec) ~= size(pos, 1)
        t_vec = (0:size(pos, 1)-1)' * Ts;
    end
end

function act_norm = extract_mean_action_norm(experience)
    act_norm = NaN;
    try
        fnames = fieldnames(experience.Action);
        act_ts = experience.Action.(fnames{1});
        raw = double(act_ts.Data);
        if ndims(raw) == 3 && size(raw, 1) == 1 && size(raw, 2) == 3
            A = permute(raw, [3, 2, 1]); % sempre [N x 3]
        elseif ndims(raw) == 3 && size(raw, 1) == 3 && size(raw, 2) == 1
            A = permute(raw, [3, 1, 2]); % sempre [N x 3]
        elseif ismatrix(raw) && size(raw, 2) == 3
            A = raw;
        elseif ismatrix(raw) && size(raw, 1) == 3
            A = raw';
        else
            A = reshape(raw, [], 3);
        end
        act_norm = mean(sqrt(sum(A.^2, 2)));
    catch
        act_norm = NaN;
    end
end

function [d_min_obs, z_min] = compute_exact_clearances(pos_real, t_vec, v_buildings, dyn_obs)
    if isempty(pos_real)
        d_min_obs = NaN; z_min = NaN; return;
    end

    z_min = min(pos_real(:, 3));
    d_min_obs = inf;

    % 1. Distanza minima dagli edifici (AABB)
    if ~isempty(v_buildings)
        n_b = size(v_buildings, 3);
        bx_min = squeeze(min(v_buildings(:,1,:))); bx_max = squeeze(max(v_buildings(:,1,:)));
        by_min = squeeze(min(v_buildings(:,2,:))); by_max = squeeze(max(v_buildings(:,2,:)));
        bz_min = squeeze(min(v_buildings(:,3,:))); bz_max = squeeze(max(v_buildings(:,3,:)));
        for b = 1:n_b
            dx = max(0, max(bx_min(b) - pos_real(:,1), pos_real(:,1) - bx_max(b)));
            dy = max(0, max(by_min(b) - pos_real(:,2), pos_real(:,2) - by_max(b)));
            dz = max(0, max(bz_min(b) - pos_real(:,3), pos_real(:,3) - bz_max(b)));
            d_b = min(sqrt(dx.^2 + dy.^2 + dz.^2));
            if d_b < d_min_obs
                d_min_obs = d_b;
            end
        end
    end

    % 2. Distanza minima dagli ostacoli sferici dinamici/statici
    if ~isempty(dyn_obs)
        for k = 1:numel(dyn_obs)
            r = dyn_obs(k).radius;
            if r <= 0, continue; end
            p0_row = reshape(double(dyn_obs(k).p0), 1, 3);
            v_row  = reshape(double(dyn_obs(k).v),  1, 3);
            c_t = p0_row + t_vec * v_row;
            d_s = min(sqrt(sum((pos_real - c_t).^2, 2)) - r);
            if d_s < d_min_obs
                d_min_obs = d_s;
            end
        end
    end

    if isinf(d_min_obs), d_min_obs = NaN; end
    d_min_obs = max(0, d_min_obs);
end

function [L_act, L_ref, T_act, T_ref, rmse_trk, mean_jerk] = compute_trajectory_metrics(pos_real, t_vec, sim_pos_des)
    if size(pos_real, 1) < 4
        L_act = NaN; L_ref = NaN; T_act = NaN; T_ref = NaN; rmse_trk = NaN; mean_jerk = NaN;
        return;
    end

    diffs_act = diff(pos_real, 1, 1);
    L_act = sum(sqrt(sum(diffs_act.^2, 2)));
    T_act = t_vec(end); % simulazione inizia sempre a t = 0 s (sample 1 scartato è t=0)

    pos_des = double(sim_pos_des.Data);
    t_des   = double(sim_pos_des.Time(:));
    step_des = sqrt(sum(diff(pos_des, 1, 1).^2, 2));
    last_moving = find(step_des > 1e-4, 1, 'last');
    if isempty(last_moving), last_moving = size(pos_des, 1) - 1; end
    pos_des_trim = pos_des(1:last_moving+1, :);

    L_ref = sum(sqrt(sum(diff(pos_des_trim, 1, 1).^2, 2)));
    T_ref = t_des(last_moving+1) - t_des(1);

    pos_des_interp = interp1(t_des, pos_des, t_vec, 'linear', 'extrap');
    err_vec = pos_real - pos_des_interp;
    rmse_trk = sqrt(mean(sum(err_vec.^2, 2)));

    dt_eff = median(diff(t_vec));
    if dt_eff <= 0, dt_eff = 0.1; end
    vel  = diff(pos_real, 1, 1) / dt_eff;
    acc  = diff(vel, 1, 1) / dt_eff;
    jerk = diff(acc, 1, 1) / dt_eff;
    mean_jerk = mean(sqrt(sum(jerk.^2, 2)));
end

function val = safe_mean(x)
    if isempty(x)
        val = NaN;
    else
        val = mean(x, 'omitnan');
    end
end

function export_markdown_summary(T, md_path)
    fid = fopen(md_path, 'w');
    if fid == -1, return; end
    fprintf(fid, '# Risultati Benchmark da Letteratura (SAC vs APF — Ground e No-Ground)\n\n');
    fprintf(fid, '| Modello | Ground | Dataset | N (Err) | SR (%%) | Coll (%%) | Ground (%%) | Fuori Rotta (%%) | Timeout (%%) | d_min (m) | z_min (m) | L/L_ref | T (s) | Jerk (m/s^3) | ||Delta p|| (m) | RMSE (m) | Inf (ms) |\n');
    fprintf(fid, '| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |\n');
    for i = 1:height(T)
        fprintf(fid, '| %s | %s | %s | %d (%d) | %.1f | %.1f | %.1f | %.1f | %.1f | %.2f | %.2f | %.3f | %.1f | %.2f | %.2f | %.2f | %.2f |\n', ...
            T.Model(i), string(T.LidarGround(i)), T.Dataset(i), T.N_Total(i), T.N_Errors(i), ...
            T.SuccessRate_pct(i), T.CollisionRate_pct(i), T.GroundCrashRate_pct(i), ...
            T.OutOfRouteRate_pct(i), T.TimeoutRate_pct(i), ...
            T.Mean_dmin_m_succ(i), T.Mean_zmin_m_succ(i), T.PathLenRatio_succ(i), ...
            T.FlightTime_s_succ(i), T.MeanJerk_ms3_succ(i), ...
            T.MeanActionNorm_succ(i), T.TrackingRMSE_m_succ(i), T.InferenceTime_ms(i));
    end
    fclose(fid);
end
