<!-- Author: Gustavo Ferreira Dias. Date: Nov 24, 2026. Purpose: Rehearse the Brazilian Portuguese seminar. -->

# Roteiro da apresentação

Os slides 1 a 18 compõem a fala. Os slides 19 e 20 servem para discussão. Os slides 21 e 22 mostram a missão completa em velocidade 1×. Inicie cada vídeo com um clique no modo de apresentação. Para uma fala de 12 minutos, narre as imagens durante a reprodução.

## 1 · Navegação cooperativa com mapas 3D

Imaginem três drones inspecionando um pátio depois de uma interdição. Cada um recebeu um destino, mas ninguém trouxe o mapa. O primeiro encontra uma parede. O segundo, do outro lado, vê uma passagem. Vale enviar essa informação? E se, ao receber o mapa, a passagem aparecer alguns centímetros deslocada? Foi essa decisão que estudamos. Vamos mostrar o que cada drone enxerga, como os três voam e quando confiar nos colegas ajudou a chegar à meta.

Fonte: Cena e câmera: scenes/field_station.ttt; presentation/evidence/field_station.zip.

## 2 · Um robô vê o que o outro não vê

CERBERUS foi um projeto de exploração subterrânea com robôs aéreos e terrestres no desafio da DARPA. O drone Alpha da fotografia pertence a esse projeto. A referência motiva o problema de combinar observações parciais. Nosso estudo isola a decisão de como usar o mapa de outro drone.

Fonte: Tranzatto et al., CERBERUS in the DARPA Subterranean Challenge (2022), fig. 1 e §§6 e 6.3, pp. 276 e 290–293. https://doi.org/10.55417/fr.2022011. Imagem recortada, CC BY 4.0: https://creativecommons.org/licenses/by/4.0/

## 3 · Qual drone está voando?

São três cópias do modelo Quadcopter instalado no CoppeliaSim. Cada cópia carrega seu próprio LiDAR simulado VPL-16. A grafia VPL-16 é a do arquivo instalado. O modelo mede 0,410 m de largura. No estudo mantemos a atitude fixa e comandamos a posição em passos de simulação. Os motores e a estabilização de um veículo real não foram avaliados.

Fonte: Cena e câmera: scenes/field_station.ttt; presentation/evidence/field_station.zip.

## 4 · Localização: de onde vem a pose?

A pose é a posição e a orientação do veículo. Em nosso simulador consultamos diretamente o estado verdadeiro. Isso é uma hipótese idealizada para separar o problema de alinhamento dos mapas do problema de localização. Não implementamos SLAM, GPS nem filtro de Kalman. Num robô físico, uma alternativa seria estimar movimento pela correspondência entre varreduras LiDAR e combinar as estimativas com dados inerciais. Essa alternativa seria avaliada contra uma referência independente.

Fonte: Verlab/UFMG, aulas 4 e 5 (transformações); aula 16, slides 22–24: https://drive.google.com/file/d/1cmWfgl2JKZYVbHwoeCSxdnvuy6OXsp36/view ; aula 18, slides 25 e 32–33: https://drive.google.com/file/d/1dvmsh0tcJsHPDyU2QR5MYszkSXD3rSTD/view . Implementação: lidar_scan.py e voxel_map.py.

## 5 · O mapa é uma grade de ocupação 3D

Voxel é uma célula cúbica. A largura medida do drone é cerca de 41 cm. Usamos um quarto dessa largura na comparação (10,25 cm por aresta) e três quartos na cena ampla (30,76 cm). A grade mais grossa reduz o número de células, ao custo de detalhe. Cada drone guarda no Python dois conjuntos de índices inteiros: livres e ocupados. As demais células são desconhecidas.

Fonte: Verlab/UFMG, aulas 4 e 5 (transformações); aula 16, slides 22–24: https://drive.google.com/file/d/1cmWfgl2JKZYVbHwoeCSxdnvuy6OXsp36/view ; aula 18, slides 25 e 32–33: https://drive.google.com/file/d/1dvmsh0tcJsHPDyU2QR5MYszkSXD3rSTD/view . Implementação: lidar_scan.py e voxel_map.py.

## 6 · Ray casting: do feixe à grade de ocupação

O método é mapeamento por grade de ocupação. A aula 18, slide 25, apresenta o modelo inverso do laser: antes do retorno há evidência de espaço livre; no retorno há evidência de obstáculo; o que fica atrás não recebe informação desse feixe. Aqui implementamos isso em 3D por ray casting: percorremos as fronteiras dos voxels em ordem, gravando estados determinísticos. Não usamos atualização probabilística por log-odds.

Fonte: Verlab/UFMG, aulas 4 e 5 (transformações); aula 16, slides 22–24: https://drive.google.com/file/d/1cmWfgl2JKZYVbHwoeCSxdnvuy6OXsp36/view ; aula 18, slides 25 e 32–33: https://drive.google.com/file/d/1dvmsh0tcJsHPDyU2QR5MYszkSXD3rSTD/view . Implementação: lidar_scan.py e voxel_map.py.

## 7 · Como os mapas são sincronizados e fundidos?

O Python avança a simulação em passos sincronizados. A cada revolução do LiDAR (5 Hz), cada drone publica seu próprio mapa para os dois pares. O receptor guarda a última versão de cada origem, transforma os centros das células para seu referencial e os converte em índices da grade. Evidência local tem prioridade; nas demais células a evidência ocupada prevalece sobre livre. A comunicação é ideal, sem perdas nem atraso de rede. O vídeo usa erro zero. Em cinco condições históricas aplicamos à cópia recebida um deslocamento de meia célula em x e um giro de aproximadamente 0,72°. Essa perturbação testa alinhamento e não altera a pose usada para voar.

Fonte: src/uav_map_sharing/map_sharing.py; scripts/run_swarm_navigation.py; map-events.jsonl no arquivo de evidências.

## 8 · A*: como escolher o próximo voxel?

Imagine seis cubos encostados nas seis faces do voxel atual. O drone pode ir para qualquer vizinho livre que satisfaça a folga. A distância Manhattan soma os valores absolutos das diferenças de índices em x, y e z. Se faltam 2, 1 e 1, serão necessários no mínimo quatro passos. Um obstáculo pode tornar o trajeto mais longo. A* usa passos já percorridos mais essa estimativa. Quando a meta não é alcançável no mapa atual, a busca escolhe uma célula livre alcançável ao lado do desconhecido.

Fonte: Hart, Nilsson e Raphael, 1968, https://doi.org/10.1109/TSSC.1968.300136 ; Yamauchi, 1997, §2, https://doi.org/10.1109/CIRA.1997.613851 . Gráfico: trajetórias registradas, ensaio ocluso de referência, results/swarm_navigation.json. Arquivo occluded_reference.json no pacote de ensaios.

## 9 · Como o drone evita colisões?

O caminho é dividido em segmentos retos com aceleração e frenagem. O controlador testa a linha central em espaço livre e a folga da caixa do veículo em relação aos obstáculos conhecidos. Antes de aplicar cada passo testa o movimento no mapa local. As caixas móveis de pares são reservadas para evitar cruzamentos simultâneos. Um comando rejeitado pode levar a espera ou replanejamento. Após o passo, o simulador verifica contato. Espaço desconhecido junto ao corpo e impasses entre pares continuam possíveis.

Fonte: Hart, Nilsson e Raphael, 1968, https://doi.org/10.1109/TSSC.1968.300136 ; Yamauchi, 1997, §2, https://doi.org/10.1109/CIRA.1997.613851 . Gráfico: trajetórias registradas, ensaio ocluso de referência, results/swarm_navigation.json. Arquivo occluded_reference.json no pacote de ensaios.

## 10 · O que muda entre as quatro estratégias?

Imagine uma parede avistada apenas pelo drone 2. Na estratégia local, o drone 1 ignora o relato. Na direta, inclui a parede na sua grade. Na fixa, além de incluí-la, deixa a mesma margem extra de uma célula para todos os obstáculos recebidos. Na adaptativa, calcula a margem a partir dos limites de erro e da distância de cada obstáculo ao emissor. Em todos os casos, a verificação do tamanho do corpo permanece ativa.

Fonte: A expressão geométrica é a derivação do projeto em map_sharing.py. Parâmetros do protocolo em scripts/run_evaluation.py. Para contexto sobre incerteza de pose, Florence et al. (2018), https://doi.org/10.1109/ICRA.2018.8463195 .

## 11 · Folga: quanto espaço deixar junto à parede?

Folga extra é uma distância que o planejador mantém além da proteção normal do corpo. Se o mapa recebido coloca a parede alguns centímetros fora do lugar, essa reserva procura compensar o deslocamento possível. No modo adaptativo a cota é T + 2r sen(θ/2): T limita a translação, θ limita a guinada e r é a distância horizontal ao emissor. No protocolo perturbado, a margem passa de meia célula na origem para uma célula no alcance máximo. O método não corrige a parede no mapa. Com erro declarado zero a margem adaptativa extra desaparece, mas a fixa continua.

Fonte: A expressão geométrica é a derivação do projeto em map_sharing.py. Parâmetros do protocolo em scripts/run_evaluation.py. Para contexto sobre incerteza de pose, Florence et al. (2018), https://doi.org/10.1109/ICRA.2018.8463195 .

## 12 · O que cada drone mapeia, visto de cima

Iniciar o vídeo imediatamente. Apontar para um drone e sua cor. A posição vai mudando enquanto os raios mostram uma amostra de feixes realmente adquiridos. A nova cena mede 12,2 por 9,9 metros e combina paredes, árvores, pedras, tanques e um abrigo. Os três destinos ficam à frente e o alcance inicial do sensor é menor que a distância até eles. Acompanhem onde as trajetórias se separam e como cada drone passa a conhecer células diferentes. O losango indica o destino de cada drone. Uma célula que aparece no mapa de um colega pode se tornar informação de planejamento para os outros na próxima troca. Aos 4,75 segundos de missão, a nova rota do drone 1 continha cinco células que apenas os colegas haviam observado como livres. É um exemplo registrado de cooperação influindo no planejamento.

Fonte: Vídeo incorporado: presentation/overhead_mapping.mp4. Reprodução: scripts/render_mapping_videos.py.

## 13 · O voo e o mapa 3D, no mesmo instante

Iniciar o segundo vídeo. A câmera do CoppeliaSim e o mapa 3D usam os mesmos instantes de simulação. Escolham uma superfície visível, como uma parede ou um tanque. O drone só acrescenta os trechos atingidos pelos feixes; são essas superfícies parciais que aparecem nos voxels. As linhas são uma amostra das medições, e o mapa acumula todas as usadas pelo controlador. O piso foi ocultado na visualização do mapa para revelar os obstáculos. O relógio permite relacionar cada movimento à atualização do mapa. O drone 2 chegou aos 34,30 segundos, o drone 3 aos 39,30 e o drone 1 aos 61,25. A última troca do mapa ocorreu aos 61,20 segundos.

Fonte: Vídeo incorporado: presentation/simulator_mapping.mp4. Mesmas versões, poses e retornos do vídeo anterior.

## 14 · Estação de campo: um voo com três drones

Esta demonstração é um único voo de três drones. A média de chegada entre os três foi de 44,95 s; o último chegou aos 61,25 s. A distância média percorrida foi 9,42 m e a média de paradas foi 1 por drone. Não são três repetições independentes.

Fonte: Cena e câmera: scenes/field_station.ttt; presentation/evidence/field_station.zip.

## 15 · Qual foi o erro do mapa?

Há três grandezas diferentes. A primeira é a localização do veículo. O controlador recebe a pose do mundo e aplica comandos cinemáticos; a diferença registrada entre posição e comando foi de zero metro por construção. A precisão de uma localização embarcada continua em aberto. A segunda é o erro de alinhamento entre mapas: neste vídeo foi configurado em zero. A terceira é a fidelidade da representação. Para medi-la, reconstruímos a visão do drone 1 na última troca. Para cada centro de voxel ocupado, medimos a distância até o triângulo mais próximo da geometria da cena. A raiz da média dessas distâncias ao quadrado foi de 10,72 centímetros, com voxels de 30,76 centímetros. O conjunto tem 2.255 centros e inclui o chão. Entre os centros associados a objetos e estruturas, o valor foi de 9,67 centímetros. Essa medida descreve as superfícies representadas. Uma parede nunca vista não entra na conta. Nesse voo tivemos 3 chegadas e 0 contatos detectados até 61,3 s. O mapa do drone 1 recebeu a versão de cada um dos dois colegas em todas as 307 trocas.

Fonte: Métrica: scripts/metrics/surface_error.py; presentation/evidence/surface_error.json. Referência de avaliação geométrica: Vizzo et al. (2021), §IV-B, eq. 2, p. 4: https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/vizzo2021icra.pdf . A medida apresentada é unilateral.

## 16 · Comparação direta: 4 ensaios, 12 missões

Comparamos quatro estratégias em quatro execuções da mesma cena, uma por estratégia, com três drones em cada. Foram 11 chegadas em 12 missões e nenhum contato. Para tempo e percurso usamos a média aritmética apenas das chegadas. Na fixa entraram D1 (25,30 s) e D2 (21,60 s); a média foi 23,45 s. D3 ficou sem rota e entra na taxa de chegada como falha. Nas outras estratégias os três chegaram em 23,05 s. Esse desenho permite uma comparação descritiva na mesma geometria.

Fonte: Dados primários: presentation/evidence/occluded_trials.zip. Um ensaio simultâneo com três drones por estratégia, resolução 0,10253064785116939 m, limite de 35 s, uma configuração.

## 17 · Série histórica: 24 ensaios, 72 missões

O resumo histórico cobre 24 ensaios: seis condições vezes quatro estratégias. Foram 72 missões individuais, 18 por estratégia. A direta obteve 100% das chegadas, a local e a adaptativa 94,4% e a fixa 88,9%. As 68 chegadas correspondem a 94,4% do total. Há uma execução por combinação, e os três drones compartilham o mesmo voo. Só as contagens foram preservadas, portanto não calculamos médias históricas de tempo ou distância. As quatro reexecuções do slide anterior reproduzem uma dessas condições e são reportadas separadamente.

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

