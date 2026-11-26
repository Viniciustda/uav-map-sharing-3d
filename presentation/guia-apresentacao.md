<!-- Author: Vinicius Trindade. Date: Nov 25, 2026. Purpose: Plan the seminar and prepare answers to likely questions. -->

# Guia da apresentação e perguntas prováveis

## 1. Plano da fala (≈12 min)

| Bloco | Slides | Tempo | Mensagem que precisa ficar |
|---|---|---|---|
| Problema | 1–2 | 1 min 30 | Um drone vê o que o outro não vê. Vale confiar no mapa do colega se ele pode estar desalinhado? |
| Plataforma | 3–4 | 1 min 30 | Três Quadcopters com LiDAR VPL-16. A pose vem exata do simulador, de propósito. |
| Método | 5–11 | 4 min | Voxels → ray casting → troca de mapas a 5 Hz → A* → checagem de colisão → quatro estratégias de folga. |
| Demonstração | 12–15 | 2 min 30 | Os vídeos mostram a cooperação: aos 4,75 s, a rota do D1 usou células vistas só pelos colegas. O erro do mapa foi de 10,72 cm com voxel de 30,76 cm. |
| Resultados | 16–19 | 2 min 30 | A direta chegou em 18/18. As margens cortaram as paradas de 13 para 8. A adaptativa só ganhou da fixa com erro zero. Compartilhar custa cerca de 9× em planejamento. |

Dicas:
- **Narre os vídeos enquanto eles rodam** (slides 12 e 13). Não espere o vídeo terminar em silêncio.
- **Diga as limitações antes que perguntem**: pose exata, voo cinemático e um ensaio por combinação. Isso tira munição da banca.
- **Frase de fechamento**: "Usar o mapa do colega ajudou a chegar, a margem reduziu paradas, e adaptar a margem só compensou quando o erro declarado era pequeno."
- **Divisão sugerida**: um apresenta problema e método (slides 1–11) e o outro a demonstração e os resultados (12–19). Quem falar menos responde mais perguntas.

## 2. Perguntas sobre o simulador e o drone

**"O Quadcopter do CoppeliaSim é ruim. Por que vocês usaram?"**
Era o modelo instalado com o simulador, e ele já tem a geometria e o LiDAR VPL-16 que precisávamos. Montar um modelo de quadrirrotor nosso seria um projeto à parte. Medimos o modelo em vez de confiar nele: largura de 0,41 m, raio envolvente de 0,29 m e meia altura de 0,24 m. Esses números entram na folga do planejador.

**"Ele voa com a dinâmica dele?"**
No começo, sim. Comandávamos o alvo (*target*) do controlador original e medimos a resposta: velocidade de pico de cerca de 0,10 m/s, sobressinal nas curvas e eixo vertical que não invertia a velocidade em 5 s. Um voo de 30 s levava minutos de tempo real e não chegava à meta. Por isso passamos para um **modelo cinemático de atitude fixa**: desligamos os scripts dos motores (`scriptDisabled`) e, a cada passo, escrevemos a posição com `sim.setObjectPosition`. Ficou registrado em `docs/implementation.md`.

**"Então o drone não é realista?"**
A dinâmica não é, e isso foi uma escolha consciente. A pergunta do trabalho é sobre **mapas compartilhados**, não sobre controle de atitude. Com a cinemática, o erro de seguimento é zero por construção, e qualquer diferença entre as estratégias vem do mapa e da folga, não do controlador. Mantivemos um perfil de velocidade com aceleração de 0,13 m/s², medida no modelo dinâmico. Validar com dinâmica de atitude está nos trabalhos futuros.

**"Como vocês detectam colisão se o drone é teleportado?"**
Depois de cada passo chamamos `sim.checkCollision` entre o corpo do drone e o chão, os obstáculos e os outros drones. Essa checagem independe do planejador: se o planejador errasse, o simulador acusaria. Houve zero contatos em todos os ensaios. A ressalva é que o movimento é discreto (0,05 s por passo), então um contato muito rápido entre dois passos poderia escapar. Com velocidade de cerca de 0,5 m/s, cada passo anda uns 2,6 cm, bem menos que o voxel.

**"Como o Python conversa com o CoppeliaSim?"**
Pela ZeroMQ Remote API (`RemoteAPIClient`), em modo síncrono (`sim.setStepping(True)`). O Python avança a simulação passo a passo, então LiDAR, mapa, plano e movimento ficam sempre no mesmo instante simulado. Por isso o tempo de relógio do planejamento (9 a 80 s por drone) não afeta o tempo simulado do voo.

**"Como funciona o LiDAR?"**
O VPL-16 do Coppelia usa sensores de visão que giram a 5 Hz. Lemos os pontos com a pose do sensor no instante da aquisição. Uma volta leva quatro passos de 0,05 s. O alcance foi configurado em 4,10 m (dez larguras do drone), e um feixe sem retorno marca livre até esse alcance. Os retornos que caem sobre o corpo de outro drone são descartados, para o colega não virar "parede" no mapa.

**"Por que a pose exata? Isso não trivializa o problema?"**
Ela isola uma variável. Se usássemos SLAM, não saberíamos se uma falha veio da localização ou do alinhamento entre mapas. Por isso injetamos um erro **controlado** só na cópia recebida: meia célula de translação e 0,72° de giro. Num robô real, a pose viria de odometria LiDAR-inercial, e o próximo passo seria medir esse erro em vez de declará-lo.

**"A comunicação é realista?"**
Não. Ela é ideal: os três drones rodam num único processo Python e trocam mapas em memória, sem perda nem atraso. São seis entregas por publicação, cada drone para os outros dois. Atraso e perda estão nos trabalhos futuros.

## 3. Perguntas sobre a implementação

**"Por que voxels de 10,25 cm?"** É um quarto da largura do drone. Isso dá resolução suficiente para passagens próximas da largura do corpo sem explodir o número de células. Na estação de campo usamos três quartos (30,76 cm) porque a cena é maior.

**"Por que não log-odds como no OctoMap?"** Com pose exata e cena estática, a atualização determinística basta: ocupado vence livre. Log-odds valem quando há ruído de sensor e de pose. É uma simplificação assumida.

**"Como é a fusão?"** O receptor guarda só a versão mais recente de cada colega, então a mesma evidência não é contada duas vezes. Ele transforma os centros das células recebidas para a própria grade. Se ele mesmo viu uma célula livre, vale a observação dele. Fora isso, ocupado vence livre. O código está em `map_sharing.py`, função `planning_view`.

**"Por que A* com 6 vizinhos?"** A heurística Manhattan é admissível nesse grafo, e a checagem de folga por eixo fica simples. O preço são rotas em escada, que juntamos em segmentos retos. Quando a meta é inalcançável no mapa atual, o drone vai à fronteira alcançável mais perto da meta (Yamauchi).

**"De onde vem a fórmula da margem adaptativa?"** Um giro θ em torno do emissor desloca um ponto a uma distância r por uma corda de 2r·sen(θ/2). Somamos a translação máxima T pela desigualdade triangular. Perto do emissor a margem é T; a 4,10 m ela dobra. É uma derivação nossa, não tirada de um artigo.

**"Por que a fixa falhou com erro zero?"** A fixa infla os obstáculos recebidos mesmo quando o alinhamento é exato. No ensaio, o segmento do D3 passou perto de uma célula vista pelo D1, a folga extra o reprovou, e aos 5,25 s não havia mais rota segura. A adaptativa, com erro declarado zero, não acrescenta margem e passou.

**"Por que as margens reduzem paradas?"** A rota já é planejada mais longe dos obstáculos recebidos. Assim, quando o drone confere o passo seguinte com o próprio LiDAR, menos movimentos são barrados. Na direta, a rota encosta em células que o drone ainda não confirmou, e ele precisa parar e esperar a observação.

**"Por que o planejamento com mapas compartilhados é 9× mais lento?"** A cada plano o drone transforma todas as células recebidas para a sua grade e calcula a folga de cada obstáculo remoto. A implementação é em Python puro, com conjuntos de índices, sem octree nem aceleração. Esse é o principal ponto a otimizar.

**"Os resultados têm significância estatística?"** Não, e não afirmamos isso. Foi um ensaio determinístico por combinação (24 ensaios, 72 missões), e os três drones de um ensaio compartilham o mesmo voo. A comparação é descritiva. Repetições com partidas diferentes estão nos próximos passos.

**"O que deu errado, ou o que vocês fariam diferente?"**
- Uma checagem estrita do volume inteiro do drone em espaço livre travava tudo, porque os feixes nunca marcam o envelope completo como livre. Adotamos a linha central livre mais a folga dos ocupados, e o texto assume que parte do corpo pode cruzar espaço desconhecido.
- A reserva entre drones pode travar em cruzamentos de frente (*deadlock*).
- Faríamos mais magnitudes de erro e larguras de passagem, que eram promessas da proposta.

## 4. Números para ter na ponta da língua

| O quê | Valor |
|---|---|
| Largura do drone / voxel da comparação / voxel da estação | 41 cm / 10,25 cm / 30,76 cm |
| LiDAR | VPL-16, 5 Hz, alcance de 4,10 m |
| Passo de simulação | 0,05 s (4 passos por volta do LiDAR) |
| Estação de campo | 3/3 chegadas, último aos 61,25 s, 0 contatos, 307 trocas de mapa |
| Erro de superfície | 10,72 cm RMS (9,67 cm só objetos) |
| Comparação | 24 ensaios, 72 missões, 68 chegadas; direta 18/18 |
| Paradas | local 21, direta 13, fixa 8, adaptativa 8 |
| Planejamento por drone | local 9 s, compartilhado de 76 a 80 s |
| Erro injetado | meia célula (5,13 cm) e 0,72° |
