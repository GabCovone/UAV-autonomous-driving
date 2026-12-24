
evalin('base', 'clear eval_scenario_idx');

path = "SAC_RL_env/";

load_system("SAC_RL_env");

if get_param(strcat(path, "pos_agente To File"), 'Commented') == "off"
    set_param(strcat(path, "pos_agente To File"), 'Commented', 'on');
end
if get_param(strcat(path, "rays_curr To File"), 'Commented') == "off"
    set_param(strcat(path, "rays_curr To File"), 'Commented', 'on');
end
if get_param(strcat(path, "sim_vel_des From Workspace"), 'Commented') == "off"
    set_param(strcat(path, "sim_vel_des From Workspace"), 'Commented', 'on');
end

displayBlks = find_system(path,'SearchDepth',1,'IncludeCommented', 'on','BlockType','Display');

for k = 1:length(displayBlks)
   set_param(displayBlks{k}, 'Commented','on');
end

save_system('SAC_RL_env')

%%

Ts = 0.1; % Tempo di campionamento (10 Hz)
rng(1);
assignin('base', 'Ts', Ts);

[obsInfo, actInfo, numObs, numAct, actLimit] = get_obsInfo_actInfo();

resumeTraining = false;
finetune = false;

if ~resumeTraining
    agent = get_RL_agent(obsInfo, actInfo, numObs, numAct, actLimit, Ts);
else
    agent_name = 'saved_agent'; % in genere agent, certe volte è saved_agent
    trainStats_name = "savedAgentResult"; % in genere trainStats, certe volte è savedAgentResult
    agent_path = 'saved_agent_v5_lv1mod_v1.mat'; 
    agent = load(agent_path, agent_name);
    agent = getfield(agent,agent_name);
    trainStats = load(agent_path, trainStats_name);
    trainStats = getfield(trainStats,trainStats_name);
end
%%

num_workers = 8;

env = get_RL_env(obsInfo, actInfo, actLimit, 'train_scenarios_L1_mod2.mat', "validation_scenarios_L1_mod2.mat", true, fullfile(pwd, 'registro_morti.txt'));

useParallel = false;

if useParallel
    delete(gcp('nocreate'))
    cluster = parcluster('local');
    cluster.NumWorkers = num_workers;
    pool = parpool(cluster, num_workers);
end

%% Training

saveAgentFrequency = 100;

trainOpts = rlTrainingOptions(...
    'MaxEpisodes', 5000, ...
    'MaxStepsPerEpisode', 3000, ... % ori era 1000
    'ScoreAveragingWindowLength', 50, ... 
    'StopTrainingCriteria', 'AverageReward', ...
    'StopTrainingValue', 10000, ... % Determine this based on your reward scaling
    'SimulationStorageType', "none", ...
    'SaveFileVersion', "-v7.3", ...
    'SaveAgentCriteria', 'EpisodeFrequency', ...
    'SaveAgentValue', saveAgentFrequency, ...
    'SaveAgentDirectory', fullfile(pwd, 'agenti_salvati') ...
);
if useParallel
    trainOpts.UseParallel = true;
    trainOpts.ParallelizationOptions.Mode = "async";
end

% 300
evalOpts = rlCustomEvaluator_fun(@evaluationFcn, ...
    "EvaluationFrequency", saveAgentFrequency);

logging = true; 
logPath = fullfile(pwd, 'registro_morti.txt');
assignin('base', 'logging', logging);
logPath_padded = sprintf('%-250s', logPath);
assignin('base', 'logPath_num', double(logPath_padded));
fileID = fopen(logPath, 'w');
if fileID ~= -1
    % Scriviamo un'intestazione pulita per l'inizio del training
    fprintf(fileID, '========================================================\n');
    fprintf(fileID, 'INIZIO NUOVO ADDESTRAMENTO: %s\n', char(datetime('now')));
    fprintf(fileID, '========================================================\n');
    fprintf(fileID, 'Ep (Worker) | Step | Reward Totale | Motivo Terminazione\n');
    fprintf(fileID, '--------------------------------------------------------\n');
    fclose(fileID);
    disp('File di log inizializzato con successo.');
else
    error('Impossibile creare il file di log. Controlla i permessi della cartella.');
end
logPath_valid = fullfile(pwd, 'registro_morti_validation.txt');
fileID = fopen(logPath_valid, 'w');
if fileID ~= -1
    % Scriviamo un'intestazione pulita per l'inizio del training
    fprintf(fileID, '========================================================\n');
    fprintf(fileID, 'INIZIO NUOVO ADDESTRAMENTO: %s\n', char(datetime('now')));
    fprintf(fileID, '========================================================\n');
    fclose(fileID);
    disp('File di validation log inizializzato con successo.');
else
    error('Impossibile creare il file di validation log. Controlla i permessi della cartella.');
end

if ~resumeTraining
    trainStats = train(agent, env, trainOpts, "Evaluator", evalOpts);
else
    if finetune
        % 1. Svuota il replay buffer dalle vecchie transizioni con la vecchia reward
        agent.AgentOptions.ResetExperienceBufferBeforeTraining = true;
        
        % 2. Raccogli transizioni fresche prima di iniziare gli aggiornamenti
        agent.AgentOptions.NumWarmStartSteps = 10000;

        agent.AgentOptions.PolicyUpdateFrequency = 4;
        
        % 3. Riduci il learning rate per non sovrascrivere la capacità di evitare le sfere
        agent.AgentOptions.ActorOptimizerOptions.LearnRate = 5e-5;
        for k = 1:numel(agent.AgentOptions.CriticOptimizerOptions)
            agent.AgentOptions.CriticOptimizerOptions(k).LearnRate = 2e-4;
        end
    
        % 4. Riattiva leggermente l'esplorazione per fargli scoprire la discesa sotto i 20 m
        agent.AgentOptions.EntropyWeightOptions.EntropyWeight = 0.05;
        
        % Avvia il fine-tuning
        trainingStats = train(agent, env, trainOpts, "Evaluator", evalOpts);
    else
        trainStats = train(agent, env, trainStats);
    end
end

%% Salva agente

agent.UseExplorationPolicy = 0;
save('trained_agent.mat', 'agent', 'trainStats');