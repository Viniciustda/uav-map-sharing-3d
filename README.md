<!--
Author: Vinicius Trindade
Date: Nov 26, 2026
Purpose: Describe the project goal, repository layout and how to run it.
-->

# Navegação cooperativa de VANTs com mapas 3D compartilhados

**Vinicius Trindade Dias Abel** (2020007112) · **Gustavo Ferreira Dias** (2017068270)
Projeto final da disciplina Robótica Móvel, DCC/UFMG, segundo semestre de 2026

## Objetivo

Três drones navegam até metas diferentes num ambiente 3D desconhecido no CoppeliaSim. Cada drone monta um mapa de voxels com o próprio LiDAR VPL-16 e recebe os mapas dos colegas. O trabalho verifica se uma folga que se ajusta ao erro de alinhamento do mapa recebido reduz paradas e falhas em relação a uma folga fixa, sem aumentar colisões. Quatro estratégias entram na comparação: local, direta, folga fixa e folga adaptativa.

## Como funciona

1. Cada drone gira o LiDAR e marca no próprio mapa de voxels (cubos de 10 cm) o que está ocupado, livre ou desconhecido.
2. A cada volta completa do LiDAR, o drone envia uma cópia do mapa para os outros dois.
3. O drone junta o mapa recebido ao seu e planeja a rota com A* em 3D, só por células livres.
4. Antes de cada movimento, o drone confere se o trecho continua seguro. Se não estiver, ele para e replaneja.

O mapa recebido pode chegar com um erro de alinhamento. Por isso, o trabalho compara quatro jeitos de usar o mapa dos colegas: ignorar (**local**), usar como veio (**direta**), afastar os obstáculos recebidos por uma folga fixa (**folga fixa**) ou por uma folga que cresce com o erro de alinhamento (**folga adaptativa**).

![Mapa de voxels da estação de campo](article/figures/field_station_voxel_map.png)

## Resultados

Nas 72 missões da comparação (quatro estratégias em 18 missões cada), o simulador não registrou nenhuma colisão.

- O compartilhamento **direto** completou as 18 missões.
- As duas **folgas** reduziram as paradas de 13 (direta) para 8, mas o tempo de planejamento cresceu cerca de 8 vezes em relação ao planejamento **local**.
- A folga adaptativa não mostrou vantagem sobre a folga fixa sob erro de alinhamento.

Os números completos e a discussão estão no artigo, em [`article/main.tex`](article/main.tex). Os vídeos da missão estão em [`presentation/`](presentation).

## Estrutura do repositório

| Pasta ou arquivo | Conteúdo |
|---|---|
| `run_project.py` | Comando único que roda a missão padrão com três drones |
| `src/uav_map_sharing/` | Mapa de voxels, LiDAR, troca de mapas, A*, controle de voo e sessão do simulador |
| `scripts/` | Execução dos ensaios, métricas, vídeos e gráficos do artigo |
| `tests/` | Testes automáticos (pytest) |
| `scenes/` | Cenas do CoppeliaSim (`.ttt`) |
| `article/` | Artigo em LaTeX, com tabelas e figuras |
| `presentation/` | Slides (PDF e LaTeX), figuras e vídeos da apresentação |
| `docs/` | Proposta e notas de implementação |

Os resultados das execuções são gravados em `results/`, que não fica no repositório. Rode os comandos abaixo para gerá-los.

## Como rodar

Requisitos: CoppeliaSim Edu 4.10 e Python 3.10 ou mais novo.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

Indique a pasta de instalação do CoppeliaSim:

```bash
export COPPELIA_ROOT="/caminho/para/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu22_04"
```

Missão padrão (três drones, cena oclusa, troca direta). O resultado sai em `results/swarm_navigation.json`:

```bash
python3 run_project.py --native
```

Comparação completa (quatro estratégias em seis condições, 24 ensaios). Os resultados saem em `results/evaluation/`:

```bash
PYTHONPATH=src .venv/bin/python scripts/run_evaluation.py --native \
  --voxel-resolution 0.10253064785116939 --output-directory results/evaluation
```

Gráficos do artigo e testes:

```bash
.venv/bin/python scripts/plot_article_efficiency.py
PYTHONPATH=src .venv/bin/python -m pytest -q
```
