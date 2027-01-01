# Progetto AISE

Il problema che è stato affrontato è il path planning di un quadricottero da un punto di partenza ad uno di destinazione in un ambiente urbano con ostacoli dinamici non previsti.

Come soluzione al problema si è elaborato un quadricottero che segue, tramite il sistema di controllo PID, una **traiettoria pre-calcolata** per evitare gli edifici, e che tramite un addestramento con reinforcement learning risulta in grado di evitare ostacoli non previsti lungo il percorso effettuando **deviazioni locali** dalla traiettoria desiderata.

Il problema è stato suddiviso in due parti:
- Si utilizzano due algoritmi di path planning - una versione modificata di RRT e APF, con ottimizzazione minimum snap  - per ottenere a priori la traiettoria desiderata del drone dalla posizione di partenza a quella destinazione, considerando unicamente gli **ostacoli prestabiliti** nell'ambiente, ossia edifici **statici** rappresentati da parallelepipedi. Corrisponde al **path planning globale**.
- Si utilizza un agente addestrato con reinforcement learning a fornire come **azioni** in ogni istante di simulazione le deviazioni di posizione $\Delta \vec{p}$ da aggiungere alla posizione desiderata in modo che il drone eviti gli **ostacoli non previsti**, **statici** o **dinamici**, rappresentati da sfere di raggio variabile che si muovono con velocità e orientamento costanti da posizioni iniziali, con parametri scelti per collidere con il percorso desiderato. Corrisponde al **path planning locale**.

#### Requisiti

MATLAB:
- Simulink control design
- Aerospace blockset
- RL toolbox
- UAV toolbox
- Optimization toolbox.
- Parallel Computing Toolbox

# Teoria
## Path planning

### Tipologie di algoritmi

L'obiettivo del path planning è di identificare un percorso ottimo o sub-ottimo da un punto di partenza da un punto di arrivo, garantendo che il percorso minimizzi il costo in termini di distanza o tempo operativo, ed eviti la collisione con ostacoli.

In generale si distinguono algoritmi di path planning graph search-based, sampling-based e basati su intelligenza artificale.

Gli algoritmi graph search-based sono deterministici e individuano il percorso ottimo in una mappa globale, ma per questo sono computazionalmente onerosi su mappe complesse. Esempi sono l'algoritmo di Dijkstra o l'algoritmo A*.

Gli algoritmi basati su intelligenza artificiale effettuano un apprendimento ripetuto su varie iterazioni tramite dati forniti, e necessitano di tempi di elaborazione lunghi. Esempi sono algoritmi genetici, o algoritmi ant colony.

Gli algoritmi di path planning sampling-based sono probabilistici e operano campionando in maniera casuale lo spazio delle configurazioni per generare un albero casuale di nodi a partire da un nodo iniziale. Man mano che il numero di campioni aumenta l'albero casuale si avvicina gradualmente all'obiettivo, fino a raggiungerlo. Questo tipo di algoritmi hanno vincoli minimi e sono adatti per problemi con vincoli anolonomi (non-holonomic contraints), cioé imposte sul moto di un corpo (anziché sulle possibili posizioni).

### RRT
L'algoritmo RRT è un algoritmo di path planning sampling-based. Utilizza il punto di partenza come nodo radice, seleziona in modo casuale un punto all'interno dello spazio di configurazione e infine
espande dal nodo figlio più vicino in direzione di quello campionato e con una determinata lunghezza di passo, individuando un nuovo nodo. Se non si verificano collisioni con gli ostacoli, il nodo appena espanso viene aggiunto all'albero di ricerca.

La ricerca prosegue finché un nodo non raggiunge la meta. Questo si verifica se il punto di arrivo rientra in un certo raggio r nell'intorno del nodo appena aggiunto.

Al termine della ricerca, l'albero di ricerca viene attraversato a ritroso per ottenere un percorso che parte dall'inizio e e termina a destinazione.

```ps
RRT algorithm
    Input:
        Nodo di partenza qstart,
        Numero di vertici K,
        Distanza incrementale Δq
    Output:
        Albero di ricerca T

    T.init(qstart)
    for k = 1 to K do
        qrand ← RAND_NODE()
        # trova nodo di T più vicino a qrand
        qnear ← NEAREST_VERTEX(T, qrand)
        # crea nodo in direzione da
        # qnear e qrand con passo Δq
        qnew ← NEW_NODE(qnear, qrand, Δq)
        if NO_COLLISION(qnew) then
            T.add_vertex(qnew)
            T.add_edge(qnear, qnew)
    # backtracking per trovare il percorso
    T.rewire() 
```

Presenta vari problemi:
- È un algoritmo non informato, ossia non fa uso della conoscenza della posizione dell'obiettivo nella ricerca.
- Il campionamento casuale può sia portare a ricerche in zone già molto esplorate e aumentare il tempo di ricerca, sia a individuare nodi ridondanti che aumentano la lunghezza del percorso ottenuto.
- Il percorso ottenuto è una linea spezzata, un insieme di segmenti tra nodi successivi, quindi non è continuo e va reso tale.

## Migliorie adottate

Per mitigare i problemi dovuti ad un campionamento non informato e l'aggiunta di nodi ridondanti:
- Si fa uso di una strategia di campionamento dinamica che esclude regioni già esplorate e tiene in considerazione l'influenza dei nodi precedentemente creati.
- Si integra un metodo di Artificial Potential Field (APF) per l'espansione di nodi che tiene in considerazione gli ostacoli nell'ambiente e i punti target.
- I nodi figli di ogni punto del path sono selezionati nuovamente per ridurre la dimensione del percorso, eliminando il problema di nodi ridondanti.

Inoltre, si effettua a valle una ottimizzazione della traiettoria con una Minimum Snap Polynomial spline, per rendere il percorso continuo.

### Mitigazione della ridondanza delle regioni con campionamento dinamico

Il problema della ricerca in zone già esplorate si può evidenziare considerando che l'unico vincolo nell'espansione di un nodo è che sia il più vicino ad un punto casuale campionato e che il passo sia $\Delta q$, mentre il punto determina la direzione. Dato che il nodo obiettivo è ricercato in un intorno di raggio r di un qualsiasi nodo aggiunto all'albero, questo può portare ad una sovrapposizione tra l'intorno del nuovo nodo creato e quelli dei nodi già presenti, ossia la nuova zona di ricerca è ridotta rispetto a quella che si avrebbe senza sovrapposizioni.

![alt text](imgs/rrt_overlap.png =350x)

Questo problema si può ridurre ri-campionando il punto verso cui direzionare l'espansione se il punto ricade all'interno delle regioni già esplorate, cioé in un qualsiasi intorno di raggio $r$ un punto dell'albero, ripetendo il ri-campionamento fino a quando si ottiene un punto esterno alle regioni e che è quindi usato per direzionare l'espansione. 

### APF

Un metodo APF individua le regioni intorno ad ostacoli come ad alto potenziale di campo, repulsive, e regioni senza ostacoli o vicine al target come a basso potenziale di campo, attrattive.
Per determinare un nuovo nodo non si considera solamente il vettore di direzione quella dal nodo più vicino al nodo campionato, al nodo campionato, $\overrightarrow{X_{NN}X_{rand}}$ (e di modulo $\Delta q$) ma anche i vettori di potenziale, in modo che la direzione di espansione si allontani dagli ostacoli, si avvicini ad una zona senza ostacoli, e si avvicini al punto target.

Questo si implementa valutando la direzione risultante come somma delle direzioni verso l'attrazione delle zone senza ostacoli, $r_{blank}$, verso la repulsione degli ostacoli, $r_{goal}$, verso il target (considerata solo se si è abbastanza vicini secondo una soglia $s$), e verso il punto campionato, pesate per i rispettivi coefficienti di correlazione tra il punto di espansione e i vari aspetti.

$$r=p_r \cdot r_r + p_{blank} \cdot r_{blank} + p_{obs} \cdot r_{obs} + p_{goal} \cdot r_{goal}$$

![alt text](imgs/rrt_apf_expansion.png =350x)

### Campionamento dinamico

Per rimuovere path e nodi ridondanti si adotta la seguente tecnica:

Siano $X_1$, $X_2$, $...$ $X_N$ i punti di una spezzata che rappresenta il path. Se l'ottimizzazione avviene da $X_1$, si connette ripetutamente $X_1$ con $X_i$ a partire da $i=2$ fino a che si individua un segmento da $X_1$ a un certo $X_K$ che collide con un ostacolo. Il segmento da $X_1$ a $X_{k-1}$ è selezionato come ottimizzazione del path da $X_1$ a $X_{k-1}$. Il procedimento si ripete a partire da $X_{k-1}$.

Per evitare che un nuovo segmento sia troppo vicino ad un ostacolo, quando la distanza tra un nuovo segmento e un ostacolo è al di sotto di una certa soglia si aggiunge un nodo con distanza pari alla soglia tramite cui il path è riconfigurato.

![alt text](imgs/rrt_path_opt_1.png =350x)

![alt text](imgs/rrt_path_opt_2.png =350x)

### Minimum snap method e corridoi di volo

Il path ottenuto si può considerare una funzione polinomiale nel tempo con vari coefficienti:

$$ p(t) = p_0 + p_1 t + p_2 t^2 + \dots + p_n t^n $$

Ma questa si può considerare a sua volta come una funzione a tratti di vari segmenti $[1,t,t^2,...,t^n] \cdot p_1$ in intervalli temporali $[t_i, t_{i+1}]$ da $i=0$ a $i=K$.

Si definisce snap la derivata quarta della posizione, quindi è la derivata terza della velocità, derivata seconda dell'accelerazione, e derivata prima dello strappo (o jerk).

$$ \frac{\mathrm{d}^4 p(t)}{\mathrm{d} t^4} = \int_0^T{{(p^{(4)}(t))}^2} $$

Nel metodo del minimum snap si va a minimizzare questa grandezza.


## Reinforcement learning con SAC

La tipologia di reinforcement learning adottata è **SAC**, un metodo **off-policy** che integra varie migliorie rispetto ad una semplice DQN, in parte presenti già in altri metodi precedenti e in parte nuove.

In un problema di Q-learning classico serve apprendere una funzione azione-valore $Q^*(s,a)$ ottima, ossia che rispetta l'equazione di Bellman:
$$
Q^*(s,a)=\mathrm{E}_{s'\sim P}\left[r(s,a)+\gamma \max_{a'}{Q^*(s',a')}\right]
$$

L'obiettivo è quello di valutare i parametri $\theta$ di una policy $\mu_\theta(s)$ che fornisce per ogni stato una azione che massimizza la funzione Q per quella coppia stato azione.

Nel deep Q-learning si ottiene una approssimazione della funzione ottima con una rete neurale $Q_\phi(s,a)$ il cui output deve essere quanto più simile possibile a quello che si otterrebbe se la funzione fosse ottima, cioè se rispettasse l'equazione di Bellman, output detto *target* $y(r,s',d)$. La funzione di loss che valuta il valore atteso della differenza quadratica tra i due output è il **mean-squared Bellman error**, MBSE.

$$
L(\phi, \mathcal{D})=\underset{(s,a,r,s',d)\sim \mathcal{D}}{\mathrm{E}} \left[\left( Q_\phi(s,a)-(\gamma \max_{a'}{Q^*(s',a')} \right)^2 \right]
$$

Si usa un replay buffer $\mathcal{D}$ che contiene transizioni precedenti perché l'equazione deve essere soddisfatta per ogni possibile transizione, e si approssima questa verifica con un certo numero di transizioni passate.

In teoria l'equazione di Bellman va applicata sulla rete stessa, ma questo rende il problema di minimizzazione instabile, quindi si usa invece una **rete Q target** $Q_{\phi_{\text{targ}}}(s',a')$ con pesi che sono aggiornati in maniera simile ad una media mobile dei pesi della rete Q di base, come $\phi_{\text{targ}} \leftarrow \rho \phi_{\text{targ}} + (1-\rho) \phi$, e per ottenere l'azione $a'$ da passare a questa rete si usa una **policy target** $\mu_{\theta_{\text{targ}}}(s')$ i cui pesi $\theta_{\text{targ}}$ sono aggiornati da quelli $\theta$ della policy da apprendere $\mu_{\theta}(s)$ usando lo stesso metodo.

La loss media per un batch di esperienze campionate dal buffer è utilizzata per effettuare gradient descent rispetto al gradiente dei parametri $\theta$ della funzione Q.

Per l'aggiornamento dei parametri della policy, nel caso continuo, come effettuato da DDPG, è possibile semplicementa valutare il gradiente del valore Q medio per le coppie stato-azione del batch con ciascuna azione data dalla policy sul rispettivo stato, ossia il gradiente $\nabla_\theta \frac{1}{|B|}\sum_{s\in B}{Q_\phi(s,\mu_\theta(s))}$, ed effettuare gradient ascent.

Rispetto a questo schema di base, SAC apporta varie modifiche:
- Sono apprese due reti Q (due "critics", da cui il termine) con mimimizzazione del MSBE rispetto al minimo output tra due reti Q target, e nell'aggiornamento della policy si usa il minimo tra gli output delle due reti in apprendimento.
- Non è appresa esplicitamente una policy target (non servono parametri $\theta_{\text{targ}}$), quindi nel valutare il target condiviso $y(r,s',d)$ si fa uso della policy corrente $\pi_\theta(\cdot|s')$ per ottenere l'azione $a'$ associata allo stato futuro $s'$, invece che della policy target.
- Si utilizza l'entropia della policy corrente come funzione di regolarizzazione (da cui il termine "soft" AC), sia nel valutare il target condiviso, sia nell'aggiornamento della policy stessa.

![alt text](imgs/sac_pseudocode.png)

# Risoluzione

Come detto, il problema è stato diviso in un path planning globale, dove sono stati applicati algoritmi appositi per ottenere traiettorie desiderate, ed uno locale, dove è applicato il reinforcement learning.

## Path planning globale

Il path planning globale è applicato nella creazione di un qualsiasi **scenario**, ossia un oggetto composto dall'insieme di:
- Una mappa urbana, ovvero uno struct composto dalle coordinate dei vertici di ciascun edificio, `v`, dal numero di edifici della mappa, `n_collision`, dai limiti massimi sulle coordinate della mappa, `x_max`, `y_max`, e `z_max`, e da punto di inizio `q_start` e punto di destinazione `q_goal`. 
- Una traiettoria desiderata, ossia serie temporali di posizione, velocità, e yaw, rispettivamente `sim_pos_des`, `sim_vel_des`, `sim_yaw_des`. Si evidenzia che la velocità è stata utilizzata unicamente per il tuning del modello UAV e per riferimento nell'evaluation, quindi non è un input né per l'agente né per l'ambiente nel RL.
- Ostacoli sferici, descritti in termini di velocità, posizione iniziale, e raggio. Con velocità nulla si ottiene un ostacolo sferico statico posto lungo la traiettoria.

Uno scenario è costruito generando prima la mappa urbana, dopodiché applicando gli algoritmi di path planning globale su di essa si ottiene una prima traiettoria che è ottimizzata con minimum snap per ottenere la traiettoria desiderata.

Il procedimento è mostrato in figura con una mappa di 1km cubo e 40 edifici:

![[plots_example_scenario.jpg]]

Assieme alla mappa urbana e traiettoria sono aggiunte le informazioni sugli ostacoli sferici, calcolate dalla traiettoria e dal tipo di ostacoli scelti in modo che sia garantita collisione con la traiettoria stessa.

Di seguito si descrive il procedimento di creazione di uno scenario con una funzione semplificata. L'effettiva funzione usata, `crea_scenari_grezzi`, crea invece assieme tutti gli scenari di un dataset in un ciclo, da una stessa configurazione, ed effettua anche più tentativi se non c'é successo nel path planning ed il filtraggio di traiettorie con pendenza troppo bassa.
```Matlab
def crea_scenario(n_collision, x_max, y_max, z_max, num_dyn_obs, statici, raggi)
	[v, q_start, q_goal] = crea_citta(n_collision, x_max, y_max, z_max);
	map = pack_struct(v, n_collision, x_max, y_max, z_max, q_start, q_goal);
	[waypoints_raw, waypoints_pruned, traguardo_raggiunto] = run_path_planning(map);
	if traguardo_raggiunto
		[ground_truth_trajectory] = MinimumSnapCorridors_3D(waypoints_pruned, map);
		[sim_pos_des, sim_vel_des, sim_yaw_des] = estrai_timeseries(ground_truth_trajectory);
		dynamic_obstacles = genera_ostacoli_dinamici(sim_pos_des, num_dyn_obs, raggi, statici);
	end
end
```

Ogni città è generata in maniera procedurale.

La funzione di path planning applica con `run_apf_rrt_star()` il procedimento precedentemente descritto di RRT modificato e APF:
1. RRT: Cerca il nodo `q_near` più vicino ad uno casuale `q_rand`
2. RRT modificato: Cerca un nodo in direzione da `q_near` a `q_rand` con passo `phi`, ma con un certo fattore di attrazione `k_attr` verso `q_goal`.
	`qnew = q_near + phi * (dir_rand + k_att * dir_goal);`
3. APF: Se ci sono edifici vicini a `qnew`, aggiunge un vettore a `qnew` formato dalla somma di ogni forza di repulsione dai centri degli edifici, proporzionale alla distanza e al fattore di repulsione `k_rep`.
Dopodiché è estratto il percorso effettivo dall'albero prodotto, ed è effettuato pruning di ogni waypoint la cui linea d'aria con il precedente non collide con un edificio.

Infine è effettuato il procedimento di minimum snap, già descritto.

## Path planning locale

Nel reinforcement learning si distingue un agente ed un ambiente. L'agente fornisce all'ambiente delle azioni, ricevendo in input dall'ambiente un **vettore di osservazioni**, un **reward** come scalare, e un **segnale binario di terminazione** che indica se un episodio è terminato o meno, e l'ambiente riceve in input le azioni dell'agente e fornisce in output osservazioni, reward, e segnale di terminazione.

Architettura complessiva:

...

L'architettura ha subito modifiche nel corso di varie iterazioni (versioni) di training di nuovi agenti, per validare i valori dei pesi nella funzione di reward, le osservazioni utili e non, e i parametri del SAC. 

### Ambiente

L'ambiente è l'insieme del sottosistema con il modello UAV utilizzato per la simulazione, e vari blocchi che si occupano di elaborare e valutare le osservazioni necessarie all'agente a partire dall'output del modello UAV, di valutare le condizioni di terminazione, così come il reward da fornire all'agente.

#### Modello UAV

Il modello UAV di cui si fa uso è formato da vari sotto-blocchi, di cui due principali:
- Un **sistema di controllo**, che prende in ingresso sia posizione e yaw desiderati, sia lo stato dell'UAV nello step di simulazione precedente, fornito in **retroazione** da una blocco di memoria esterno, e fornisce in output i valori di propulsione e orientamento (roll, pitch, e yaw).
  Questi valori sono combinati per ottenere la velocità delle eliche del drone, e sulla base della geometria dei propulsori si ottengono la forza di spinta verticale $F_z$, e il momento meccanico $M_{xyz}$ esercitato sul drone dai motori.
- Un **motore di simulazione** fisica a 6 gradi di libertà, che a partire dal momento del drone e dall'insieme di spinta verticale, forza di gravità $F_g$ e resistenza aereodinamica $F_{drag}$ valuta le equazioni di cinematica del drone per ottenere lo **stato dell'UAV successivo**, principalmente posizione $X_e$, velocità lineare $V_e$, velocità lineare, velocità angolare $\omega_b$ e orientamento $rpy$. Lo stato è inviato ad un blocco di memoria in modo da inviarlo in retroazione al sistema di controllo nello step di simulazione successivo.

![[UAV_subsystem.png]]

Il modello UAV prende in ingresso, oltre allo stato precedente, anche le **azioni** fornite dall'agente nell'istante corrente, che sono sommate ai valori desiderati della posizione prima di essere fornite al sistema di controllo.
Le azioni sono fornite in **body frame**, ossia nel sistema di riferimento con al centro il drone lungo la direzione del moto, e sono quindi convertite in **world frame**, il sistema di riferimento globale, prima di essere sommate alla posizione desiderata.

Ogni **episodio** di training inizia in uno scenario urbano differente, con il drone posto al primo punto della posizione desiderata, e termina con successo solo se il drone raggiunge il target entro 2 metri di distanza. Dataset di training, validation e testing sono ciascuno un insieme di scenari.

#### Osservazioni

Gli ostacoli, sia statici che dinamici, sono rilevati tramite **ray tracing** con 256 raggi di massimo 50 metri con origine il drone e uniformemente distribuiti in una sfera nel suo intorno, simulando in maniera grossolana la rilevazione che si otterrebbe elaborando la point cloud di un LiDAR. Il risultato della rilevazione è un insieme di 256 valori tra 0 e 20 che sono normalizzati tra 0 e 1, dove uno zero indica una collisione, un 1 indica l'assenza di ostacoli nei 20 metri del raggio, e un valore intermedio indica la presenza di un ostacolo entro il limite di rilevazione. L'intersezione è valutata con i palazzi, con gli ostacoli statici e dinamici, e con il terreno.

Il range massimo dei raggi è stato scelto considerando le velocità a cui il drone può viaggiare nelle traiettorie di riferimento, fino a 20 m/s, come verrà descritto in seguito.

Il seguente è l'algoritmo di estrazione dei raggi:
```
...da copiaincollare pulito...
```

Dai raggi si preleva la distanza di quello più vicino al di sotto del drone, che è utilizzato come riferimento di **altitudine**, `altitude_norm`, e si preleva anche il **raggio con distanza minima** tra quelli valutati senza il terreno, `d_min`.
Questi due valori sono già normalizzati tra 0 e 1 per costruzione e permettono di separare la rilevazione degli ostacoli da quella del terreno, che è stata necessaria per assegnare una penalità ridotta alla vicinanza al terreno in modo che il drone riesca ad atterrare.
Oltre ad i raggi è estratta anche la **velocità lineare** $V_e$ come informazione di stato corrente del drone, ed è calcolato un **vettore diretto verso il goal** che è unitario tranne per quando ci si avvicina al goal entro il raggio di rilevazione del lidar, 50 metri, dove diventa normalizzato rispetto alla distanza.
Infine, si valuta anche l'**errore di posizione**, valutato come la differenza tra la posizione corrente e quella desiderata, e convertito in body frame, per un totale di 8 componenti.

Assieme al vettore dei raggi (di 256 componenti), si ottiene il vettore di osservazioni in ingresso all'agente di RL.

Ogni osservazione è stata scelta perché legata ad aspetti della funzione di reward: i raggi sono utilizzati per la penalità con ostacoli o terreno, il raggio a distanza minima è usato nella penalità per ostacoli, l'altitudine è usata nella penalità con il terreno, l'errore di posizione è fornito perché correlato con le azioni dell'agente, che sono usate nella penalità per le azioni, e fornisce quindi un feedback analogo, e infine velocità e vettore verso il goal forniscono un feedback simile al reward di progresso verso il goal.

#### Terminazione

Un episodio termina con un fallimento se si verifica uno schianto a terra, una collisione, una deviazione eccessiva dalla traiettoria desiderata, o se il drone si ferma in prossimità del goal per troppo tempo (evento che si può verificare se il terreno è visto come un ostacolo). Viceversa, un episodio termina con successo se il drone raggiunge la destinazione in un intorno di 2 metri. La terminazione si valuta con un sotto-blocco apposito che prende in ingresso tempo corrente, posizione corrente, desiderata, e vettore di raggi corrente.

#### Funzione di reward

La funzione di reward distingue reward che sono applicati ad ogni step, e reward che sono valutati a fine episodio. I reward di fine episodio sono due, uno negativo nel caso di fallimento, ed uno positivo nel caso di successo. I reward ad ogni step sono:
- Penalità quadratica per **azioni** troppo elevate, che incentiva l'agente ad applicare azioni solo quando strettamente necessario.
- Penalità quadratica per la presenza di **ostacoli** nelle vicinanze, eccetto il terreno, che incentiva l'agente ad allontanarsi dagli ostacoli.  È nulla se non ci sono ostacoli nelle vicinanze.
  Questa penalità incorre solo a metà del range massimo dei raggi, in modo da non penalizzare inutilmente l'agente per la presenza di nuovi ostacoli lontani ma comunque lasciando la possibilità di rilevarli.
- Penalità quadratica per vicinanza al **suolo**, attiva solo al di sotto di 3 metri. È stata introdotta per separarla dalla penalità degli ostacoli e attribuirne un peso minore nel reward, in modo che sia comunque possibile l'atterraggio, come verrà descritto in seguito.
- Reward fisso se ci si avvicina al **goal**.
È valutata la somma pesata delle varie componenti.

La funzione di reward è la seguente:
...

### Architettura reti critics e actor

Il SAC richiede due reti critics, oltre ad una rete actor. Le reti sono le seguenti:

...

Si evidenzia che i bias della rete actor sono inizializzati a zero, mentre i pesi sono piccoli valori casuali. ... (da completare, ci sono varie piccole modifiche per maggiore stabilità)

L'architettura degli actor e critic è rimasta pressoché invariata, essendo reti MLP, quindi relativamente semplici da elaborare e addestrare, e nonostante la loro semplicità si è ugualmente riuscito ad ottenere risultati soddisfacenti.

### Training e testing

Il training è effettuato per un numero di episodi variabile, ed è fermato manualmente una volta che le performance di evaluation appaiono stabili o iniziano a decrescere (overfitting). L'evaluation è stata effettuata ogni 100 episodi su 8 scenari fissi. Ad ogni evaluation è salvato l'agente risultante (`saved_agent`), così come è salvato l'agente quando il training viene terminato (`trained_agent`).

Tra gli agenti salvati, si sono considerati per il testing gli agenti con validation più alta e non discorde con i valori di training, uno o due a seconda della versione.

#### Scenari

È stato fatto uso di varie tipologie di scenari:
- **L1**: Scenari semplici, cubici con 800 metri di lato, inizialmente con 5 edifici ma aumentati a 10 (L1_mod2) per un agente successivo, con traiettorie perlopiù lineari verso l'alto o il basso, e con una sola sfera statica lungo il percorso di raggio variabile tra 2 e 5 metri.
  Sono gli unici scenari utilizzati per il training, oltre ad essere usato per il testing.
- **L2**: Scenari di 1km di lato, con 40 edifici, senza nessun ostacolo lungo il percorso. Sono stati usati solo occasionalmente per testing, dato che per i percorsi già ottenuti con il path planning globale nessun agente ha mai avuto problemi su questo tipo di scenari. Questa tipologia e successive hanno 25 scenari di testing ciascuna.
- **L3**: Scenari di 1km di lato con pochi edifici, 4 in numero, ma con 5 ostacoli dinamici lungo il percorso. Sono stati usati in fase di testing.
- **L4**: Scenari di 1km di lato con 50 edifici e con 5 ostacoli dinamici lungo il percorso. Sono stati usati in fase di testing.

Sono stati usati solamente gli scenari L1 in fase di training perché, nonostante la semplicità, si è riscontrato che ogni agente generalizza bene a scenari più complessi anche solo dopo aver appreso come schivare ostacoli statici.

Per la presenza di più edifici questo si può spiegare considerando che il grosso del lavoro nella navigazione degli edifici è effettuato dal path planning globale, mentre è con la presenza di ostacoli dinamici che si è potuto constatare che l'approccio appreso con soli ostacoli statici singoli è in grado di generalizzare anche ad ostacoli dinamici in gruppi arbitrari.

#### Problematiche e modifiche apportate

Per fare in modo che l'agente sia fisicamente in grado di schivare in tempo gli ostacoli, è stato necessario innanzitutto scegliere correttamente una distanza massima di rilevazione degli ostacoli e i limiti superiori alle azioni:
- La distanza di rilevazione è stata scelta di 50 metri perché le traiettorie desiderate possono raggiungere velocità di 20 m/s, dunque in questo modo si ha un tempo di reazione massimo di $50\ m\div20\ m/s = 2.5 s$.
- Per poter schivare ostacoli con raggio di $5$ metri, con un ingombro del drone di $0.5$ metri di raggio (usato per valutare una collisione), il residuo di posizione deve poter raggiungere $5.5$ metri in modulo. Tenendo conto anche del lag dovuto al loop esterno dei PID XY che si saturano ad una variazione improvvisa, si è scelto un margine ulteriore di $2$ metri, e per consentire più facilmente schivate anche solo laterali rispetto a quelle diagonali si è applicato il limite non al modulo del vettore posizione ma a ciascun componente, quindi ogni componente in valore assoluto è stato limitato ad un massimo di $7.5$ metri.

Stabiliti i corretti parametri, già al primo addestramento sugli scenari L1 sono state ottenute performance decenti, ma con una problematica rilevante: è presente un conflitto tra il task di schivare gli ostacoli, e l'atterraggio su un target vicino al terreno, perché il terreno è considerato un ostacolo al pari di ogni altro.

Il problema si era manifestato con l'agente che rallenta di molto in prossimità del target, fino a deviare, o schiantarsi, oppure raggiungere il goal, ma con penalità molto elevate. È per questo motivo che è stata introdotta una condizione terminale di timeout apposita per rilevare questa casistica (inizialmente assimilata a deviazioni eccessive, poi distinta da v4 in poi).

Per mitigare il problema è stata effettuata una separazione tra la penalità di vicinanza con il terreno da quella con il resto degli ostacoli, come descritto nella funzione di reward. La penalità del terreno ha peso minore, ed una soglia di attivazione scelta inizialmente di 15 metri ma ridotta per l'ultimo agente (v6) a 3 metri dal terreno. Assieme ad altre modifiche sui parametri del SAC per rendere più stabile le variazioni dei pesi, a valle del training si è ottenuto l'agente v4. Il problema era ridotto, ma ugualmente presente.

Mitigazione ulteriore si è ottenuta adattando anche lo spazio delle osservazioni alla modifica del reward, separando il raggio a distanza minima valutato dal lidar privo di terreno, da quello valutato con il terreno, in modo che l'agente abbia dei feedback correlati ad entrambi i reward, anziché uno singolo.

Ultimamente, a questo problema sono state individuate due soluzioni separate:
- Addestrare l'agente con una tolleranza_goal elevata, ossia la minima distanza dal goal prima che si ottenga una terminazione con successo, in modo che non ci sia proprio il problema dell'atterraggio, e testarlo senza il terreno presente nel lidar e con tolleranza ripristinata a quella di base. L'agente risultante è `v5`.
- Addestrare l'agente su un dataset con maggiore rappresentanza degli scenari con goal vicino al terreno. È stato costruito un insieme di 100 scenari simili a quelli in L1, ossia con un ostacolo statico ciascuno, ma con 10 edifici in più, e con l'80% di percorsi verso il basso e il restante 20% di percorsi verso l'alto. il dataset utilizzato è `train_scenarios_L1_mod2`, e l'agente risultante è `v6b_l1mod2`.

La prima soluzione ha consentito a priori di evitare il problema, ma ha l'ovvio svantaggio che non è più presente rilevazione del terreno; se introdotto, l'agente risente ugualmente dei problemi di timeout al goal. È però la soluzione che ha prodotto l'agente con prestazioni migliori in ogni scenario, con ottime capacità di generalizzazione. Si può spiegare questo dalla semplificazione del problema che ha spronato quindi l'agente ad adottare un approccio altrettanto semplice nei confronti degli ostacoli; non è però molto irrealistica come semplificazione, dato che il path valutato nella fase di path planning globale è scelto appositamente per avere punto iniziale e finale privi di ostacoli nelle vicinanze.
Se la rilevazione del terreno è comunque rilevante nel percorso intermedio, una ulteriore soluzione è quella di azzerare forzatamente le azioni in prossimità del goal.

La seconda soluzione, invece, ha prodotto un agente con prestazioni leggermente peggiori del precedente, ma in grado di evitare attivamente il terreno se in stretta prossimità. La riduzione di performance si può spiegare perché il tempo di training prima di ottenere performance di validation positive è aumentato dalla necessità di risolvere il problema dei timeout, ma questo ha causato anche l'agente ad essere troppo sensibile alla presenza di ostacoli, dato che il problema di schivarli è invece molto più semplice, e quindi l'agente risultante è più instabile.

breve cronologia agenti (da rimuovere)
Tutti gli agenti usati in testing sono saved_agent_(etc...).
da agente_v2 ho identificato il problema dei timeout, poi ho visto che l'agente non riesce a schivare con un lidar con raggio 20m
agente_v3: inserimento timer e terminazione per timeout, sostituzione distanza goal con vettore goal, e aggiunta d_min => 7 osservazioni, raggio lidar aumentato a 50m, componenti azioni a 7.5 metri, cambio inizializzazione pesi.
agente_v4: separata terminazione per timeout da deviazione eccessiva, e calcolo penalità del terreno da altri ostacoli con attivazione sotto 15 metri, velocità portata in body frame, modificati parametri SAC per renderlo più stabile
agente_v5a: aggiunta altitude_norm
agente_v5: addestramento con tolleranza_goal pari a 10 metri, penalità del terreno ridotta
agente_6: tolleranza riportata a 2 metri, poi addestramento con nuovo dataset liv1mod2.

## Benchmarking

test su manhattan e confronto con altri modelli



