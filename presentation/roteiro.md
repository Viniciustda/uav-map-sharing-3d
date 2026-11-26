<!-- Author: Gustavo Ferreira Dias and Vinicius Trindade. Date: Nov 26, 2026. Purpose: Rehearse the Brazilian Portuguese seminar. -->

# Roteiro da apresentação

Este roteiro repete as notas do apresentador da versão final no Google Slides. Os slides 1 a 19 compõem a fala, os slides 20 e 21 servem de apoio e o slide 22 abre as perguntas. Nos slides 12 e 13 o vídeo começa sozinho; narre enquanto ele roda.

## 1 · Navegação cooperativa com mapas 3D

Imaginem três drones inspecionando um pátio depois de uma interdição. Cada um tem um destino, mas ninguém tem o mapa.

Um drone encontra uma parede. Outro, do outro lado, vê uma passagem. Vale mandar essa informação para o colega? E se o mapa recebido vier alguns centímetros deslocado?

É essa decisão que estudamos: quando um drone deve confiar no mapa que outro drone envia.

## 2 · Um robô vê o que o outro não vê

A motivação vem de casos reais, como o projeto CERBERUS, que explorou túneis sem GPS com robôs aéreos e terrestres no desafio da DARPA.

Cada robô vê só uma parte do ambiente, e juntar essas observações é difícil.

No nosso experimento, três drones têm metas diferentes, e cada um decide como usar o mapa dos colegas.

## 3 · Qual drone está voando?

Usamos três cópias do Quadcopter que vem com o CoppeliaSim.

Cada uma carrega seu próprio LiDAR VPL-16: 16 canais, 5 voltas por segundo e alcance de 4,10 metros.

Medimos o drone: ele tem 41 centímetros de largura. Esse número define o tamanho do voxel e a folga do planejador.

## 4 · Localização: de onde vem a pose?

Para mapear, cada leitura do LiDAR precisa ser colocada no mundo. Para isso precisamos da pose do drone, que é a posição e a orientação.

Aqui pegamos a pose exata do simulador. Fizemos isso de propósito, para separar o erro de localização do erro de alinhamento entre mapas, que é o que queremos estudar.

Num drone real, a pose viria de um estimador, como odometria LiDAR-inercial.

## 5 · O mapa é uma grade de ocupação 3D

O mapa é uma grade de cubos, os voxels.

Na comparação das estratégias, cada voxel tem 10,25 centímetros, um quarto da largura do drone. Na cena maior dos vídeos usamos 30,76 centímetros, para ter menos células.

Cada drone guarda dois conjuntos: as células livres e as ocupadas. Todo o resto é desconhecido.

## 6 · Ray casting: do feixe à grade de ocupação

Para preencher a grade usamos ray casting. Para cada feixe, percorremos em ordem os voxels que ele atravessa.

Os voxels antes do ponto de retorno viram livres. O voxel do retorno vira ocupado. O que está atrás continua desconhecido.

Se o feixe não volta, marcamos livre até o alcance máximo. A atualização é direta, sem probabilidades, porque a cena é estática e a pose é exata.

## 7 · Como os mapas são sincronizados e fundidos?

A cada volta do LiDAR, ou seja, a cada 0,2 segundo, cada drone publica seu mapa para os outros dois.

Quem recebe guarda só a versão mais recente de cada colega, para não contar a mesma informação duas vezes. Depois transforma as células recebidas para a própria grade e junta tudo. Se houver conflito, vale o que o próprio drone viu.

A comunicação é ideal, sem perda nem atraso. Nos testes com erro, deslocamos a cópia recebida em meia célula e giramos 0,72 grau.

## 8 · A*: como escolher o próximo voxel?

Para planejar usamos A*. O drone anda de um voxel para um vizinho que divide uma face com ele: são seis vizinhos, sem diagonais.

A heurística é a distância Manhattan. Se faltam 2 passos em x, 1 em y e 1 em z, faltam pelo menos 4.

Quando a meta ainda não aparece no mapa, o drone vai até a fronteira mais próxima da meta, que é a borda entre o que ele conhece e o desconhecido.

## 9 · Como o drone evita colisões?

O caminho vira segmentos retos, com aceleração e frenagem.

Antes de cada passo, o drone confere no próprio mapa se o caminho está livre e se o corpo fica longe dos obstáculos. Entre os drones, cada um reserva o espaço que vai ocupar no próximo passo, para não cruzarem ao mesmo tempo.

Se o passo é barrado, o drone para, espera ou replaneja. O voo é cinemático: colocamos a posição a cada passo, e o simulador confere se houve contato.

## 10 · O que muda entre as quatro estratégias?

Comparamos quatro jeitos de usar o mapa dos colegas.

Na local, o drone ignora os colegas. Na direta, usa o mapa recebido do jeito que chegou. Na fixa, soma uma célula de margem em volta de todo obstáculo recebido. Na adaptativa, a margem depende do erro declarado e da distância até quem mandou o mapa.

O drone e o planejador são os mesmos nas quatro.

## 11 · Folga: quanto espaço deixar junto à parede?

Por que margem? Se o mapa recebido está deslocado, uma parede pode aparecer fora do lugar.

A margem adaptativa cobre esse deslocamento. Perto de quem enviou, ela é igual ao erro de translação, 5,13 centímetros. Longe, o giro pesa mais, e a 4,10 metros ela chega a 10,25 centímetros.

Essa margem se soma ao tamanho do drone, então um corredor estreito pode ficar fechado.

## 12 · O que cada drone mapeia, visto de cima

Este vídeo mostra a missão vista de cima. Cada cor é um drone, e o losango é o destino dele. As linhas são feixes reais do LiDAR.

Reparem como cada drone conhece partes diferentes do pátio.

Aos 4,75 segundos, a nova rota do drone 1 passou por cinco células que só os colegas tinham visto. É a cooperação mudando o caminho.

## 13 · O voo e o mapa 3D, no mesmo instante

Aqui está o mesmo voo: à esquerda a câmera do simulador, à direita o mapa 3D do drone 1, no mesmo instante.

O mapa só ganha as superfícies que os feixes atingem. Escondemos o chão para mostrar os obstáculos.

O drone 2 chegou aos 34,3 segundos, o drone 3 aos 39,3 e o drone 1 aos 61,25.

## 14 · Estação de campo: um voo com três drones

Resumindo esse voo: os três drones chegaram e não houve nenhum contato.

Em média, chegaram aos 44,95 segundos, percorreram 9,42 metros e pararam uma vez.

É um único voo com três drones, não três repetições.

## 15 · Qual foi o erro do mapa?

Quanto o mapa erra? Pegamos o mapa do drone 1 no fim do voo e medimos a distância de cada voxel ocupado até a superfície real mais próxima.

O erro médio quadrático foi de 10,72 centímetros, com voxels de 30,76. É cerca de um terço do voxel. Só nos objetos, sem o chão, foi 9,67.

A medida vale para o que foi observado: uma parede que ninguém viu não entra na conta.

## 16 · Comparação direta: 4 ensaios, 12 missões

Agora a comparação. Rodamos as quatro estratégias na mesma cena, com três drones em cada uma.

Foram 11 chegadas em 12 e nenhum contato. Só a fixa perdeu um drone: o drone 3 ficou sem rota aos 5,25 segundos, porque a margem extra fechou a passagem.

Nas outras, os três chegaram em 23,05 segundos.

## 17 · Comparação completa: 24 ensaios, 72 missões

Repetimos isso em seis cenários diferentes, somando 24 ensaios e 72 missões.

A direta chegou em todas as 18. A local e a adaptativa chegaram em 17, e a fixa em 16.

É um ensaio por combinação, então a comparação é descritiva, sem estatística.

## 18 · As margens reduziram as paradas em 38%

Mas chegar não é tudo. As margens reduziram as paradas: a direta parou 13 vezes, e a fixa e a adaptativa só 8, uma queda de 38%.

Isso acontece porque a rota já sai mais longe dos obstáculos recebidos, então menos passos são barrados durante o voo.

O custo é o tempo: usar o mapa dos colegas deixou o planejamento cerca de nove vezes mais lento.

## 19 · Quando usar cada estratégia?

Então, quando usar cada uma?

A local serve quando não há colegas. A direta foi a que mais chegou e funciona bem quando os mapas estão alinhados. A fixa é simples, mas fecha passagens mesmo sem erro. A adaptativa faz sentido quando o erro é conhecido: com erro zero, ela passou onde a fixa travou.

Os próximos passos são estimar a pose de verdade e testar mais erros e atrasos de rede.

## 20 · Apoio · chegadas nas seis condições

Slide de apoio. Mostra as chegadas em cada um dos seis cenários. Usar só se perguntarem por um cenário específico.

## 21 · Apoio · referências

Estas são as referências do trabalho. Passar rápido para o slide de dúvidas.

## 22 · Dúvidas?

Obrigado. Estamos abertos a perguntas.

Se perguntarem sobre o simulador, o drone ou a implementação, use o [guia de perguntas](guia-apresentacao.md) e as [perguntas e respostas](perguntas-e-respostas.md).

## Referências

- Slides das aulas de Robótica Móvel (UFMG): aulas 4 e 5 (transformações e espaço de configurações), 13 (A* e heurísticas), 16 (sensores laser) e 18 (mapeamento em grade de ocupação). https://github.com/verlab/dcc042-robotica-movel
- Tranzatto et al. (2022). CERBERUS no desafio subterrâneo da DARPA. https://doi.org/10.55417/fr.2022011 (a foto do slide 2 é um recorte da figura 1, licença CC BY 4.0)
- Hart, Nilsson e Raphael (1968). A*. https://doi.org/10.1109/TSSC.1968.300136
- Yamauchi (1997). Exploração por fronteiras. https://doi.org/10.1109/CIRA.1997.613851
- Hornung et al. (2013). OctoMap. https://doi.org/10.1007/s10514-012-9321-0
- Vizzo et al. (2021). Erro de superfície em mapas LiDAR. https://doi.org/10.1109/ICRA48506.2021.9562069
