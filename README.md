<!--
Author: Vinicius Trindade
Date: Nov 26, 2026
Purpose: Describe the project goal, repository layout and how to run it.
-->

# Navegação cooperativa de VANTs com mapas 3D compartilhados

**Vinicius Trindade Dias Abel** (2020007112) · **Gustavo Ferreira Dias** (2017068270)
Robótica Móvel, DCC/UFMG, segundo semestre de 2026

## Objetivo

Três drones navegam até metas diferentes num ambiente 3D desconhecido no CoppeliaSim. Cada drone monta um mapa de voxels com o próprio LiDAR VPL-16 e recebe os mapas dos colegas. O trabalho verifica se uma folga que se ajusta ao erro de alinhamento do mapa recebido reduz paradas e falhas em relação a uma folga fixa, sem aumentar colisões. Quatro estratégias entram na comparação: local, direta, folga fixa e folga adaptativa.

## Estrutura do repositório

| Pasta ou arquivo | Conteúdo |
|---|---|
| `run_project.py` | Comando único que roda a missão padrão com três drones |
| `src/uav_map_sharing/` | Mapa de voxels, LiDAR, troca de mapas, A*, controle de voo e sessão do simulador |
| `scripts/` | Execução dos ensaios, métricas, vídeos e gráficos do artigo |
| `tests/` | Testes automáticos |
| `scenes/` | Cenas do CoppeliaSim (`.ttt`) |
| `article/` | Artigo em LaTeX, com tabelas e figuras |
| `presentation/` | Slides, roteiro, vídeos e evidências da apresentação |
| `docs/` | Proposta e notas de implementação |
| `results/` | Resultados gerados (os 24 ensaios ficam em `results/evaluation/`) |

## Como rodar

Requisitos: CoppeliaSim Edu 4.10 e Python 3.10 ou mais novo.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

O código procura o CoppeliaSim em `~/Aplicativos` e `~/Desktop/RoboticaMovel`. Se ele estiver em outra pasta, indique o caminho:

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
