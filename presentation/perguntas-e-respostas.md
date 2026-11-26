<!-- Author: Vinicius Trindade. Date: Nov 26, 2026. Purpose: Answer likely seminar questions about the method, results and drone model. -->

# Perguntas e respostas para a apresentação

Gustavo, revisei os slides e anotei as dúvidas que a banca pode levantar, com as respostas conferidas no código. Os números dos slides são os da versão no Google Slides.

## Slide 3: o drone e o LiDAR

**Como sabemos que o drone tem 41 cm?**
Pela caixa envolvente do modelo no próprio CoppeliaSim. O `create_swarm_scene.py` lê `modelbbox_min_x` e `modelbbox_max_x` do Quadcopter e calcula máximo − mínimo, que dá 0,4101 m. É a largura real do modelo, não um valor escolhido.

**Como o alcance ficou em 4,10 m?**
O alcance é uma convenção nossa de 10 larguras do drone (10 × 0,41 m). O código muda o plano de corte distante das câmeras de profundidade que formam o VPL-16 (`configure_range_sensor`, em `lidar_scan.py`). Tudo além de 4,10 m o sensor não enxerga.

## Slide 4: localização

**Como a pose transforma cada retorno do LiDAR em um ponto no mundo?**
O LiDAR mede o ponto no referencial dele. O simulador fornece a matriz do sensor no instante da leitura, com rotação R e posição t. O ponto no mundo é p_mundo = R · p_sensor + t, a transformação homogênea das aulas (`transform_points`, em `coppelia_sensor.py`).

**O que é odometria LiDAR-inercial?**
"Inercial" vem da IMU, a unidade de medida inercial, com acelerômetro e giroscópio. Esse tipo de odometria estima o movimento comparando varreduras consecutivas do LiDAR e usa a IMU para cobrir movimentos rápidos. Num drone real, é assim que se estimaria a pose que, no nosso trabalho, vem pronta do simulador.

## Slide 5: tamanho do voxel

**De onde vêm 10,25 cm e 30,76 cm?**
São a aresta do voxel, e os dois derivam da largura do drone:
- 10,25 cm é ¼ da largura. Usamos esse valor nos 24 ensaios da comparação, uma cena pequena com passagens estreitas.
- 30,76 cm é ¾ da largura. Usamos esse valor na estação de campo dos vídeos, uma cena de 12 × 10 m, onde um voxel menor deixaria o processamento lento demais.

As duas proporções são convenções do projeto.

## Slide 8: gráfico das trajetórias

**Por que os três caminhos do gráfico são iguais, se nos vídeos os obstáculos eram diferentes?**
Porque o gráfico é da cena controlada "oclusa", usada na comparação das estratégias, e não da estação de campo. Nessa cena, cada drone tem a própria faixa com um obstáculo idêntico, 3 larguras à frente, então os três desviam do mesmo jeito. A cena dos vídeos é outra.

## Slide 10: erro declarado

**Como sabemos o erro declarado?**
Não medimos: nós o definimos. Aplicamos um erro conhecido na cópia recebida do mapa e informamos o mesmo valor como limite à estratégia adaptativa. Num sistema real, esse limite viria da incerteza do estimador de pose, por exemplo da covariância de um filtro de Kalman. É uma limitação do trabalho: a adaptativa conhecia o tamanho exato do erro.

## Slide 11: valores da margem

**De onde vêm 5,13 cm, 0,72° e 10,25 cm?**
Todos saem do voxel de 10,25 cm:
- A translação é meia célula, 5,13 cm.
- O giro foi escolhido para deslocar um ponto em meia célula no alcance máximo: 2 · 4,10 · sen(θ/2) = 5,13 cm, o que dá θ ≈ 0,72°.
- A margem adaptativa é T + 2r·sen(θ/2). Perto do emissor ela vale 5,13 cm. A 4,10 m ela vale 5,13 + 5,13 = 10,25 cm, uma célula inteira.

## Slide 13: estratégia dos vídeos

**Qual das quatro estratégias aparece nos vídeos?**
A troca direta, com erro zero. Os vídeos mostram o mapeamento e a cooperação. A comparação entre estratégias está nos slides 16 a 18.

## Slide 19: conclusões

**Como chegamos às conclusões da tabela?**
- **Local**: é o caso natural quando não há colegas. Foi a que mais parou (21 vezes) e perdeu um drone no obstáculo largo.
- **Direta**: chegou em 18 de 18, mas parou mais que as margens (13 contra 8). Funciona quando o mapa está alinhado.
- **Fixa**: falhou em "várias alturas" e com erro zero, porque infla os obstáculos mesmo sem erro e fecha passagens.
- **Adaptativa**: com erro zero, a margem dela some, e ela passou onde a fixa travou. Com erro, empatou com a fixa.

Como é um ensaio por combinação, isso é uma interpretação descritiva, não uma regra estatística.

## Slide 20: as seis condições

| Condição | O que muda |
|---|---|
| Aberto, com erro | Sem obstáculos. Só testa o voo |
| Ocluso, com erro | Um obstáculo à frente de cada drone, escondendo o caminho |
| Várias alturas, com erro | Obstáculos com 1, 2 e 3 larguras de altura. Obriga a planejar em 3D |
| Ocluso, alinhamento exato | Mesma cena oclusa, sem erro nos mapas |
| Obstáculo largo, com erro | Obstáculos de 2,5 larguras, com vão de 1,5 largura entre eles |
| Partida deslocada, com erro | Drones começam deslocados um voxel para o lado |

"Com erro" significa a perturbação de 5,13 cm e 0,72° na cópia recebida.

## Perguntas gerais sobre o trabalho

**Como o drone planeja e navega?**
1. A cada volta do LiDAR, atualiza o próprio mapa e recebe os mapas dos colegas.
2. Planeja com A\* um caminho completo no mapa combinado até a meta. Se a meta ainda está em área desconhecida, planeja até a fronteira mais próxima dela.
3. Segue o caminho em segmentos retos.
4. Antes de cada passo, confere no próprio mapa se o passo é seguro e reserva o espaço contra os colegas. Se o passo é barrado, para, espera ou replaneja.

**A estratégia é reativa, deliberativa ou híbrida?**
Híbrida. O A\* sobre o mapa é a parte deliberativa. As checagens a cada passo, com parada imediata, são a parte reativa. O replanejamento quando o mapa muda junta as duas.

**O problema é de navegação, localização ou mapeamento?**
É navegação com mapeamento cooperativo: o mapa é construído durante o voo e usado para navegar. A localização ficou fora do problema de propósito, porque a pose vem exata do simulador. No lugar dela entra o erro de alinhamento entre mapas, que injetamos de forma controlada.

**Qual é o objetivo do trabalho?**
Verificar se uma margem que se ajusta à incerteza do mapa recebido reduz paradas e desvios em relação a uma margem fixa, sem aumentar colisões.

**O trabalho responde a esse objetivo?**
Em parte. O sistema completo foi implementado: mapeamento 3D, troca de mapas com erro controlado, quatro estratégias e a mesma navegação para todas. Nas condições testadas, as margens reduziram as paradas de 13 para 8 sem colisões, e a adaptativa só superou a fixa com erro zero. A conclusão é limitada por três motivos:
- há um ensaio por combinação;
- testamos uma única magnitude de erro;
- o erro declarado é igual ao erro real.

Resposta sugerida para a banca: "Construímos o sistema completo e respondemos à pergunta nas condições testadas. As margens reduzem paradas, mas a adaptativa só se destacou com erro zero. Para uma conclusão geral, faltam mais magnitudes de erro, repetições e um erro estimado em vez de declarado."

## O drone do CoppeliaSim

**Como usamos o Quadcopter, se ele é tão instável?**
Passamos por duas fases, registradas em `docs/implementation.md`.

**Fase 1, com a física do drone.** O modelo vem com um controlador que segue uma esfera-alvo. Movíamos essa esfera ao longo da rota do A\*. Antes, medimos a resposta a um degrau de um voxel em cada eixo:

| Eixo | Velocidade de pico | Frenagem | Passou do ponto |
|---|---|---|---|
| x | 0,14 m/s | 0,14 m/s² | 2,9 cm |
| y | 0,14 m/s | 0,14 m/s² | 2,7 cm |
| z | 0,08 m/s | não inverteu em 5 s | 0,6 cm |

Com esses dados definimos velocidade de 0,08 m/s, aceleração de 0,13 m/s² e regras de curva: o drone só muda de direção quando já está perto do ponto e a frenagem estimada cabe numa tolerância.

**Quais foram as dificuldades?**
1. **Sobressinal nas curvas.** O drone passava do ponto de virada. Num teste, passou 3,3 cm, cruzou a borda de um voxel e a checagem de segurança o parou (`no_safe_route`).
2. **Eixo vertical lento.** No eixo z, a velocidade não invertia em 5 s. Num teste de 60 s, o drone ficou parado perto de um waypoint desde os 30 s.
3. **Muito lento para experimentar.** Um voo de 30 s simulados levava 208 s de relógio e terminava a 1,58 m da meta. Um teste de 90 s passou do limite de 10 minutos.
4. **Atrapalhava a comparação.** Com o controlador oscilando, uma parada podia vir do controle e não do mapa, que é justamente o que queríamos medir.

**Fase 2, modelo cinemático (a usada em todos os resultados).**
1. Desligamos os scripts de controle e de motores (`scriptDisabled`).
2. Marcamos o modelo como não dinâmico (`modelproperty_not_dynamic`).
3. A cada passo de 0,05 s, o Python escreve a posição do drone com `sim.setObjectPosition`, seguindo um perfil com aceleração e frenagem, com atitude fixa.
4. O simulador continua checando contato a cada passo com `sim.checkCollision`.

Mantivemos do drone:
- a geometria, usada na folga;
- o LiDAR VPL-16 montado nele;
- a aceleração de 0,13 m/s² medida na fase 1.

A velocidade passou a ser de um voxel por volta do LiDAR, cerca de 0,51 m/s, sem oscilação.

**O que perdemos com isso?**
- O drone real inclina ao acelerar, e o sensor inclina junto. Aqui isso não acontece.
- O erro de seguimento é zero por construção.
- Não validamos se um quadrirrotor real seguiria essas rotas com segurança.

**Resposta sugerida para a banca:** "O controlador original do Quadcopter era lento e oscilava. Medimos a resposta dele: cerca de 0,14 m/s de pico, até 3 cm de sobressinal nas curvas e um eixo vertical que não assentava em 5 s. Com ele, um voo de 30 s levava mais de 3 minutos e não chegava à meta, e as paradas vinham do controle, não do mapa. Como a pergunta do trabalho é sobre mapas compartilhados, trocamos para um modelo cinemático de atitude fixa: desligamos os motores e posicionamos o drone a cada passo, mantendo a geometria, o LiDAR e a checagem de colisão do simulador. Assim, a diferença entre as estratégias vem só do mapa. Não validamos a dinâmica real, e esse é um próximo passo."
