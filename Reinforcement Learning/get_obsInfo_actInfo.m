function [obsInfo, actInfo, numObs, numAct, actLimit] = get_obsInfo_actInfo()
    % Definizione costanti del problema
    
    numDelays = 1; % di based 3, 1 per debugging
    assignin('base', 'delays', numDelays);
    baseNumRays = 256;
    assignin('base', 'num_rays', baseNumRays);
    numRays = baseNumRays * numDelays; % 256 raggi x 3 step (frame stacking)
    numState = 8; % 3 vel, 3 vettore goal, 1 d_min e 1 altitude_norm
    numErrors = 3; % errore di posizione
    numObs = numState + numRays + numErrors;
    numAct = 3; % 3 componenti posizione

    % Spazio delle Osservazioni (Observation Space)
    obsInfo = rlNumericSpec([1 numObs]);
    obsInfo.Name = 'UAV_Observations';
    
    % Spazio delle Azioni (Action Space) :
    
    % Limiti massimi sulle deviazioni
    max_delta_pos = 7.5;  % +/- 7.5 metri

    actLimit = [max_delta_pos*ones(3,1)];

    actInfo = rlNumericSpec([1 numAct], ...
        'LowerLimit', -actLimit', ...
        'UpperLimit', actLimit');
    actInfo.Name = 'Residual_Actions';
end