<!-- Author: Gustavo Ferreira Dias. Date: Nov 24, 2026. Purpose: Rehearse the Brazilian Portuguese seminar. -->

# Roteiro da apresentação

Os slides 1 a 18 compõem a fala. Os slides 19 e 20 servem para discussão. Os slides 21 e 22 mostram a missão completa em velocidade 1×. Inicie cada vídeo com um clique no modo de apresentação. Para uma fala de 12 minutos, narre as imagens durante a reprodução.

## 1 · Navegação cooperativa com mapas 3D

Imaginem três drones inspecionando um pátio depois de uma interdição. Cada um recebeu um destino, mas ninguém trouxe o mapa. O primeiro encontra uma parede. O segundo, do outro lado, vê uma passagem. Vale enviar essa informação? E se, ao receber o mapa, a passagem aparecer alguns centímetros deslocada? Foi essa decisão que estudamos. Vamos mostrar o que cada drone enxerga, como os três voam e quando confiar nos colegas ajudou a chegar à meta.

Fonte: Cena e câmera: scenes/field_station.ttt; presentation/evidence/field_station.zip.

## 2 · Um robô vê o que o outro não vê

Esse problema existe fora da simulação. No projeto CERBERUS, robôs exploraram túneis onde o GPS não estava disponível. O sistema precisou estimar poses e reunir os submapas enviados pelos robôs para construir uma representação do ambiente. O nosso recorte é menor e permite fazer uma comparação controlada. Damos a três quadricópteros destinos conhecidos em uma cena desconhecida. Mantemos o sensor e o planejador e mudamos a maneira de usar os mapas recebidos. A pergunta é operacional: se a posição de uma parede informada pelo colega estiver errada, compensa aumentar a folga e talvez fechar a única passagem?

Fonte: Tranzatto et al., CERBERUS in the DARPA Subterranean Challenge (2022), fig. 1 e §§6 e 6.3, pp. 276 e 290–293. https://doi.org/10.55417/fr.2022011. Imagem recortada, CC BY 4.0: https://creativecommons.org/licenses/by/4.0/

## 3 · Qual drone está voando?

São três cópias do modelo Quadcopter instalado no CoppeliaSim. Cada cópia carrega seu próprio LiDAR simulado VPL-16. A grafia VPL-16 é a do arquivo instalado. O modelo mede 0,410 m de largura. No estudo mantemos a atitude fixa e comandamos a posição em passos de simulação. Os motores e a estabilização de um veículo real não foram avaliados.

Fonte: Cena e câmera: scenes/field_station.ttt; presentation/evidence/field_station.zip.

## 4 · Como o drone sabe onde está?

O CoppeliaSim fornece a posição e a orientação verdadeiras. Ao adquirir cada setor, gravamos a transformação rígida daquele instante. Aplicamos a rotação e a translação ao retorno medido no referencial óptico. O resultado é um ponto em metros no mesmo referencial do mundo para todos os drones. GPS, filtro de Kalman e SLAM não fazem parte da localização implementada. O ruído experimental entra depois na cópia de mapa recebida.

Fonte: Verlab/UFMG, aulas 4 e 5 (transformações); aula 16, slides 22–24: https://drive.google.com/file/d/1cmWfgl2JKZYVbHwoeCSxdnvuy6OXsp36/view ; aula 18, slides 25 e 32–33: https://drive.google.com/file/d/1dvmsh0tcJsHPDyU2QR5MYszkSXD3rSTD/view . Implementação: lidar_scan.py e voxel_map.py.

## 5 · O mapa é uma grade de ocupação 3D

Um voxel é uma célula cúbica. Para uma aresta h, o índice é (piso(x/h), piso(y/h), piso(z/h)). Em Python, cada mapa VoxelMap guarda dois conjuntos de índices inteiros: livres e ocupados. A ausência nos dois representa desconhecido. É uma grade esparsa, com atualização determinística. A resolução é 10,25 cm no comparativo e 30,76 cm na estação maior. A representação dispensa reservar memória para cada célula desconhecida.

Fonte: Verlab/UFMG, aulas 4 e 5 (transformações); aula 16, slides 22–24: https://drive.google.com/file/d/1cmWfgl2JKZYVbHwoeCSxdnvuy6OXsp36/view ; aula 18, slides 25 e 32–33: https://drive.google.com/file/d/1dvmsh0tcJsHPDyU2QR5MYszkSXD3rSTD/view . Implementação: lidar_scan.py e voxel_map.py.

## 6 · Como os raios preenchem a grade?

Usamos o modelo Quadcopter do CoppeliaSim com o sensor simulado chamado VPL-16. São dezesseis canais e uma volta completa a cada dois décimos de segundo. O desenho é um corte esquemático de um feixe. O simulador nos dá a transformação do sensor para o mundo no instante da leitura. Percorremos a grade em 3D: as células atravessadas ficam livres; a do retorno fica ocupada. Atrás do obstáculo, aquele feixe não acrescenta informação. Sem retorno, só marcamos livre até o alcance configurado de 4,10 metros. Isso liga transformações rígidas, sensores de distância e grades de ocupação das aulas. Na nossa grade, a atualização é determinística. A posição vem do simulador; não executamos um estimador de pose.

Fonte: Verlab/UFMG, aulas 4 e 5 (transformações); aula 16, slides 22–24: https://drive.google.com/file/d/1cmWfgl2JKZYVbHwoeCSxdnvuy6OXsp36/view ; aula 18, slides 25 e 32–33: https://drive.google.com/file/d/1dvmsh0tcJsHPDyU2QR5MYszkSXD3rSTD/view . Implementação: lidar_scan.py e voxel_map.py.

## 7 · Como o mapa chega aos colegas?

Reparem no caminho de uma mensagem. Ao completar uma varredura, o drone 2 publica uma cópia do seu próprio mapa, com identificador, versão e posição de referência. Os drones 1 e 3 recebem a mesma versão. Cada receptor guarda a versão mais recente de cada colega e monta a própria visão de planejamento. Num conflito, a observação local tem prioridade. Com três drones, cada rodada registra seis entregas direcionadas. Um controlador Python organiza tudo na mesma máquina. A comunicação aqui é ideal e síncrona. No vídeo, o mapa combinado será o que o drone 1 consegue montar com essas mensagens.

Fonte: src/uav_map_sharing/map_sharing.py; scripts/run_swarm_navigation.py; map-events.jsonl no arquivo de evidências.

## 8 · Como o drone encontra um caminho?

Primeiro procuramos uma sequência de células livres ligadas à meta. Usamos A estrela em seis direções: avançar ou recuar em cada um dos três eixos. A soma das diferenças em x, y e z guia a busca. Quando ainda não existe caminho conhecido, o drone procura uma fronteira: uma célula livre e alcançável ao lado de espaço desconhecido. Entre as candidatas, prefere a mais próxima da meta. Ele agrupa passos alinhados em segmentos, acelera e freia. Antes de cada movimento, verifica o espaço observado e reserva o volume de movimento entre os drones. Se surge um obstáculo, pode parar e refazer a rota. A aula de espaço de configurações explica por que um corpo com volume precisa de folga; a aula 13 apresenta a busca A estrela. A imagem registra o desvio de três drones numa missão com obstáculos. O voo é cinemático e mantém a atitude fixa. O teto de velocidade equivale a um voxel por volta do LiDAR: 0,513 metro por segundo no protocolo e 1,538 na estação, que usa uma grade mais larga. A aceleração nominal é 0,13 metro por segundo ao quadrado. A checagem de contatos ocorre depois de cada passo, e regiões desconhecidas ao lado da trajetória ainda são uma limitação.

Fonte: Hart, Nilsson e Raphael, 1968, https://doi.org/10.1109/TSSC.1968.300136 ; Yamauchi, 1997, §2, https://doi.org/10.1109/CIRA.1997.613851 . Gráfico: trajetórias registradas, ensaio ocluso de referência, results/swarm_navigation.json. Arquivo occluded_reference.json no pacote de ensaios.

## 9 · Como o drone evita colisões?

O caminho é dividido em segmentos retos com aceleração e frenagem. O controlador testa a linha central em espaço livre e a folga da caixa do veículo em relação aos obstáculos conhecidos. Antes de aplicar cada passo testa o movimento no mapa local. As caixas móveis de pares são reservadas para evitar cruzamentos simultâneos. Um comando rejeitado pode levar a espera ou replanejamento. Após o passo, o simulador verifica contato. Espaço desconhecido junto ao corpo e impasses entre pares continuam possíveis.

Fonte: Hart, Nilsson e Raphael, 1968, https://doi.org/10.1109/TSSC.1968.300136 ; Yamauchi, 1997, §2, https://doi.org/10.1109/CIRA.1997.613851 . Gráfico: trajetórias registradas, ensaio ocluso de referência, results/swarm_navigation.json. Arquivo occluded_reference.json no pacote de ensaios.

## 10 · O que muda entre as quatro estratégias?

Todos usam o mesmo planejador e a mesma proteção física do corpo. O local só planeja com o que viu. O direto incorpora observações alheias. A terceira estratégia acrescenta uma margem fixa em torno dos obstáculos recebidos. Nossa quarta estratégia usa a geometria do erro: uma rotação pequena desloca muito mais uma parede distante do que uma parede perto de quem a mediu. Somamos a cota de translação ao comprimento da corda correspondente ao erro angular. No protocolo, um voxel mede cerca de dez centímetros. Injetamos meia célula em x e um ângulo que deslocaria meia célula no limite do sensor. A margem adaptativa cresce de aproximadamente cinco para dez centímetros nesse intervalo. Com alinhamento exato, a margem adaptativa extra cai a zero. Isso protege o planejamento contra incerteza, sem corrigir a estimativa da parede.

Fonte: A expressão geométrica é a derivação do projeto em map_sharing.py. Parâmetros do protocolo em scripts/run_evaluation.py. Para contexto sobre incerteza de pose, Florence et al. (2018), https://doi.org/10.1109/ICRA.2018.8463195 .

## 11 · Por que a folga depende da distância?

Uma guinada em torno da origem do mapa move mais os pontos distantes. A cota é T + 2r sen(θ/2), em que T limita a translação, θ limita a guinada e r é a distância horizontal ao emissor. No protocolo com erro, a translação é meia célula e escolhemos a guinada para deslocar meia célula adicional no horizonte. Com erro zero, o termo extra desaparece. O algoritmo aumenta a folga do planejador; o ponto observado não é corrigido.

Fonte: A expressão geométrica é a derivação do projeto em map_sharing.py. Parâmetros do protocolo em scripts/run_evaluation.py. Para contexto sobre incerteza de pose, Florence et al. (2018), https://doi.org/10.1109/ICRA.2018.8463195 .

## 12 · O que cada drone mapeia, visto de cima

Iniciar o vídeo imediatamente. Apontar para um drone e sua cor. A posição vai mudando enquanto os raios mostram uma amostra de feixes realmente adquiridos. A nova cena mede 12,2 por 9,9 metros e combina paredes, árvores, pedras, tanques e um abrigo. Os três destinos ficam à frente e o alcance inicial do sensor é menor que a distância até eles. Acompanhem onde as trajetórias se separam e como cada drone passa a conhecer células diferentes. O losango indica o destino de cada drone. Uma célula que aparece no mapa de um colega pode se tornar informação de planejamento para os outros na próxima troca. Aos 4,75 segundos de missão, a nova rota do drone 1 continha cinco células que apenas os colegas haviam observado como livres. É um exemplo registrado de cooperação influindo no planejamento.

Fonte: Vídeo incorporado: presentation/overhead_mapping.mp4. Reprodução: scripts/render_mapping_videos.py.

## 13 · O voo e o mapa 3D, no mesmo instante

Iniciar o segundo vídeo. A câmera do CoppeliaSim e o mapa 3D usam os mesmos instantes de simulação. Escolham uma superfície visível, como uma parede ou um tanque. O drone só acrescenta os trechos atingidos pelos feixes; são essas superfícies parciais que aparecem nos voxels. As linhas são uma amostra das medições, e o mapa acumula todas as usadas pelo controlador. O piso foi ocultado na visualização do mapa para revelar os obstáculos. O relógio permite relacionar cada movimento à atualização do mapa. O drone 2 chegou aos 34,30 segundos, o drone 3 aos 39,30 e o drone 1 aos 61,25. A última troca do mapa ocorreu aos 61,20 segundos.

Fonte: Vídeo incorporado: presentation/simulator_mapping.mp4. Mesmas versões, poses e retornos do vídeo anterior.

## 14 · Os três drones chegaram na estação de campo

As metas ficam 7,38 m à frente e o alcance do LiDAR é 4,10 m. O drone 1 precisou de duas paradas e levou mais tempo. O drone 2 chegou primeiro e o drone 3 fez uma parada. As três aeronaves trocaram 307 versões de mapa com seis entregas por rodada. O último registro de mapa está em 61,20 s, o último drone chegou aos 61,25 s e a simulação encerrou aos 61,30 s.

Fonte: Cena e câmera: scenes/field_station.ttt; presentation/evidence/field_station.zip.

## 15 · Qual foi o erro do mapa?

Há três grandezas diferentes. A primeira é a localização do veículo. O controlador recebe a pose do mundo e aplica comandos cinemáticos; a diferença registrada entre posição e comando foi de zero metro por construção. A precisão de uma localização embarcada continua em aberto. A segunda é o erro de alinhamento entre mapas: neste vídeo foi configurado em zero. A terceira é a fidelidade da representação. Para medi-la, reconstruímos a visão do drone 1 na última troca. Para cada centro de voxel ocupado, medimos a distância até o triângulo mais próximo da geometria da cena. A raiz da média dessas distâncias ao quadrado foi de 10,72 centímetros, com voxels de 30,76 centímetros. O conjunto tem 2.255 centros e inclui o chão. Entre os centros associados a objetos e estruturas, o valor foi de 9,67 centímetros. Essa medida descreve as superfícies representadas. Uma parede nunca vista não entra na conta. Nesse voo tivemos 3 chegadas e 0 contatos detectados até 61,3 s. O mapa do drone 1 recebeu a versão de cada um dos dois colegas em todas as 307 trocas.

Fonte: Métrica: scripts/metrics/surface_error.py; presentation/evidence/surface_error.json. Referência de avaliação geométrica: Vizzo et al. (2021), §IV-B, eq. 2, p. 4: https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/vizzo2021icra.pdf . A medida apresentada é unilateral.

## 16 · A margem fixa bloqueou uma passagem

Aqui os quatro métodos voaram na mesma geometria oclusa, com três drones, alinhamento exato e limite de 35 segundos. Conservar a mesma cena ajuda a isolar a decisão sobre a margem. As chegadas foram: local 3/3, direta 3/3, fixa 2/3, adaptativa 3/3. A coluna de tempo considera somente quem chegou. Cada execução contém três drones interagindo; portanto, três chegadas não são três repetições independentes. Esses arquivos estão salvos junto com os slides. É possível conferir por drone as posições, as decisões de rota e os contatos. O protocolo mais amplo inclui seis condições. O próximo slide mostra o que esse conjunto acrescenta e qual é a sua limitação. O D3 parou sem rota aos 5,25 s. O log mostra um obstáculo remoto do D1 no veto ao segmento anterior.

Fonte: Dados primários: presentation/evidence/occluded_trials.zip. Um ensaio simultâneo com três drones por estratégia, resolução 0,10253064785116939 m, limite de 35 s, uma configuração.

## 17 · Qual estratégia chegou mais vezes?

No resumo histórico, o direto obteve 18 chegadas em 18 missões. O local chegou em 17: a diferença apareceu com o obstáculo largo. O mapa do colega pode completar uma rota ainda invisível ao próprio drone. Em vários níveis de altura, os dois modos com folga extra chegaram duas vezes em três, enquanto o direto chegou três. Geometricamente, aumentar o obstáculo também estreita o corredor utilizável. Com erro zero, a margem fixa continua presente e a adaptativa desaparece. Nos cinco cenários com erro injetado, a adaptativa e a fixa empataram em chegadas. O modo local permite planejar mesmo sem receber mensagens. A margem fixa é simples quando há uma folga conhecida para toda a cena; a adaptativa permite variar a folga com a distância se as cotas de erro forem confiáveis. Esse conjunto tem só um ensaio por estratégia e condição, e seus registros brutos se perderam. Usamos os totais como evidência descritiva e identificamos separadamente os voos que podem ser recalculados hoje.

Fonte: Fonte histórica: article/main.tex, tabela de chegadas, versão da main 36fc33e. São seis condições e um ensaio por condição e estratégia. Arquivos individuais históricos indisponíveis.

## 18 · Quando usar cada estratégia?

O modo local é a base quando os pares estão indisponíveis. A troca direta teve o maior número de chegadas no conjunto histórico, com a vantagem de não sacrificar folga em passagens estreitas. Uma margem fixa serve de referência simples quando há um único limite defensável. A adaptativa tem justificativa geométrica quando as cotas de erro são conhecidas e a distância varia. Nas cinco condições históricas com erro não superou a fixa em chegadas. Para avançar, medir deriva com odometria e repetir com diferentes corredores e atrasos na rede.

Fonte: Para os dados e a metodologia: presentation/evidence/, article/main.tex, docs/implementation.md; código da main em src/uav_map_sharing.

## 19 · Apoio · chegadas nas seis condições históricas

Cada célula conta chegadas entre três drones. A comparação histórica é descritiva. A condição oclusa com alinhamento exato também foi repetida e os quatro arquivos atuais estão arquivados.

Fonte: Fonte histórica: article/main.tex, tabela de chegadas, versão da main 36fc33e. São seis condições e um ensaio por condição e estratégia. Arquivos individuais históricos indisponíveis.

## 20 · Apoio · referências

As fontes e os links para leitura estão no roteiro. As aulas de sensores e mapeamento fundamentam a interpretação dos feixes. A regra de folga adaptativa é uma derivação do projeto.

## 21 · Mapeamento em tempo real · vista superior

Em modo de apresentação, acompanhe os três drones desde a partida e a expansão de cada mapa local. Cada segundo de vídeo representa um segundo simulado. A última publicação ocorre aos 61,20 s. O quadro final permanece por mais dois segundos.

## 22 · Mapeamento em tempo real · voo e mapa 3D

Escolha um drone na câmera à esquerda e siga seus feixes. À direita, observe quando os voxels correspondentes surgem no mapa combinado do drone 1. Os dois painéis usam as mesmas 307 publicações da missão.

## Material de apoio



- [Aulas de Robótica Móvel da UFMG](https://github.com/verlab/dcc042-robotica-movel). Aula 5, pp. 30–35, espaço de configurações. Aula 13, pp. 38–40, A* e heurísticas. Aula 16, pp. 22–24, sensores laser. Aula 18, p. 25 e pp. 32–33, modelo inverso e conversão para a grade.
- [Tranzatto et al., CERBERUS in the DARPA Subterranean Challenge (2022)](https://doi.org/10.55417/fr.2022011). Figura 1 e seções 6 e 6.3, pp. 276, 290 e 292–293. A imagem do slide 2 é um recorte da figura 1, com [licença CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
- [Hart, Nilsson e Raphael (1968), A*](https://doi.org/10.1109/TSSC.1968.300136) e [Yamauchi (1997), exploração por fronteiras](https://doi.org/10.1109/CIRA.1997.613851), seção 2. A preferência por fronteiras próximas da meta é uma escolha do projeto.
- [Hornung et al. (2013), OctoMap](https://doi.org/10.1007/s10514-012-9321-0), seção 3.3. Referência para distinguir espaço livre, ocupado e desconhecido. O projeto usa conjuntos de índices de voxel e atualização determinística.
- [Florence et al. (2018), NanoMap](https://doi.org/10.1109/ICRA.2018.8463195), contexto de planejamento sob incerteza de pose. A margem adaptativa dos slides é a derivação geométrica do projeto.
- [Vizzo et al. (2021), análise de precisão de mapeamento](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/vizzo2021icra.pdf#page=4), seção IV-B. Neste trabalho a distância é unidirecional, de cada centro ocupado à superfície estática mais próxima.

