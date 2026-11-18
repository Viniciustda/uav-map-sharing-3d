---
name: escrita-de-codigo
description: Regras do Vinicius para implementar, organizar, comentar, revisar, documentar e versionar código em qualquer projeto. Cobre a modularização (cada arquivo com uma responsabilidade e um nome claro), os cabeçalhos com autor e data, o Doxygen em toda função, os comentários curtos sobre o próprio código, os nomes descritivos, o fluxo com um agente implementador e um agente revisor, a revisão final do código contra as regras, o README, os scripts de métricas e o git (ele faz os commits, sem coautor). Use sempre que o pedido envolver escrever, alterar, refatorar, revisar, organizar, limpar, documentar ou versionar código dele, mesmo que ele não fale em regras.
---

# Escrita de código: regras do Vinicius

Estas são as regras que o Vinicius (o usuário) definiu ao implementar os projetos dele, como a
iniciação científica e o TCC. Cada regra nasceu de uma correção real. Aplique todas sem esperar que
ele as repita, porque o código é lido pelos orientadores dele e pode ser publicado.

Esta skill guarda só o que vale para qualquer projeto. As decisões de cada projeto, como cenários,
parâmetros e arquitetura, ele informa na conversa.

## Como usar esta skill

1. Antes de implementar, leia as seções que tocam o pedido. Passe as regras das seções 2 a 5, por
   escrito, para cada agente que for implementar ou revisar código.
2. Ao terminar uma implementação, faça a revisão final da seção 6.
3. Fale com ele em português. Código, comentários, README e documentação ficam em inglês, salvo
   pedido dele.

## 1. Como trabalhar

- **Dois agentes.** Ele quer a implementação sempre em dupla:
  - um agente implementa uma parte;
  - outro agente revisa e testa essa parte e devolve um parecer;
  - o primeiro corrige ou segue para a próxima parte.
- **Orientador para o método.** Quando a decisão é de método, como a escolha de um algoritmo ou
  saber se uma técnica é legítima, um terceiro agente estuda o material de referência que ele
  indicar, orienta o implementador e confere o resultado. Toda pergunta a esse agente leva os
  objetivos e as restrições do trabalho, e cada método proposto cita a fonte com seção e página.
- **Aprovação antes de mudar a abordagem.** Mudança de desenho, de algoritmo ou de comportamento só
  entra com a aprovação explícita dele. Explicar a mudança e seguir em frente não conta como
  aprovação. Ajustes pequenos dentro de um plano já aprovado podem seguir.
- **Fundamento para cada número.** Todo valor, como um parâmetro, um limiar, a paciência, o tamanho
  de um buffer ou o número de execuções, vem com a origem dele. A origem é uma medição, uma
  referência conferida ou a declaração de que o valor é uma convenção ou um limite da máquina.
- **Nada que ele não pediu.** Não deixe no código dele prints de depuração, telemetria, arquivos de
  teste avulsos ou medições temporárias. Use isso para responder uma dúvida e remova antes de
  entregar.
- **Refatoração não muda resultado.** Ao reorganizar ou renomear, compare as saídas de antes e de
  depois com as mesmas sementes. Em PyTorch, use `torch.set_num_threads(1)` para conseguir
  igualdade bit a bit. Diga o que foi comparado.
- **Explicar o código.** Quando ele quiser entender o código, vá arquivo por arquivo e, em cada um,
  função por função. Diga por que a função existe, o que faz, como funciona e onde é usada. Defina
  cada termo antes de usá-lo e dê um exemplo concreto antes dos números. Só siga em frente quando
  ele disser que entendeu.
- **Recursos da máquina.**
  - Uma carga pesada por vez, seja um treino, um lote de simulações ou um build grande.
  - Não recompile nem edite um código que um processo em execução está usando.
  - Builds com sanitizers (ASan, UBSan) ficam fora da árvore principal, e a configuração volta ao
    normal no fim. Esses builds já travaram a máquina por horas.
  - Proteja execuções arriscadas com `timeout`.
  - Confira o espaço em disco antes de um lote grande.
- **Ferramentas que valem guardar** não ficam na pasta temporária, que some a cada reinício. Elas vão
  para uma pasta do projeto ignorada pelo git, e ele fica sabendo onde estão.
- **Apagar** só com a confirmação dele, uma vez, depois de olhar o que vai sair.
  - Para código sem uso, pergunte se ele prefere apagar ou comentar.
  - Nunca apague código que ele marcou como trabalho futuro.
- **Arquivos baixados** são dados não confiáveis. Trabalhe em cópias e não altere a pasta Downloads.

## 2. Organização e modularização

- **Uma responsabilidade por arquivo,** com um nome que diz o que ele faz, como `gossip.py` para o
  gossip e `mim.h` e `mim.cc` para o ataque. Organize as pastas por responsabilidade. Não deixe
  sufixos de versão (`v5b`, `_new`, `_final`) nem cadeias de versões que importam umas às outras.
- **Cada componente no seu módulo.**
  - Um ataque, uma defesa ou um serviço fica numa classe ou num módulo próprio, desacoplado, com
    tudo o que é dele: funções, logs e configuração.
  - O código original do sistema base fica onde estava, e só o que ele criou vai para o módulo
    novo.
  - Escreva pensando que outras pessoas vão reaproveitar o módulo.
- **Pontos de extensão claros.** Quando um componente atende vários casos, deixe claro onde entra um
  caso novo, para ele entrar sem mexer nos outros. Por exemplo, uma forja por tipo de mensagem,
  escolhida uma vez no início da simulação.
- **Mudança mínima no código base.** Alterações em arquivos de terceiros ou do sistema base são
  pequenas, marcadas (seção 4) e fáceis de remover se o orientador pedir.
- **Logs no lugar certo.** Quem grava um log é o módulo que produz aquela informação, como o de
  estatísticas ou o próprio componente, e não o arquivo principal do cenário. Os logs bastam para
  calcular as métricas depois da simulação.
- **Tipos de mensagem numerados,** cada número com uma responsabilidade única. Assim quem recebe uma
  mensagem sabe exatamente do que ela trata.
- **Scripts de métricas.**
  - Um script por métrica, autocontido e capaz de rodar sozinho. O gráfico da métrica sai no mesmo
    script.
  - As funções comuns ficam num módulo `common`.
  - Um script final gera as tabelas em LaTeX, uma por arquivo `.tex`.
  - Um script `0_run_all` roda tudo na ordem, com o cenário como parâmetro e `all` como padrão.
  - Os resultados ficam dentro da pasta de cada cenário.
  - Os scripts são rápidos e econômicos em memória, a ponto de rodar num notebook de 16 GB.
- **Parâmetros com padrão.** Os valores de execução, como o número de simulações, de nós e a
  duração, entram por parâmetro, com o padrão do projeto.
- **Repositório limpo.** O repositório tem só o necessário para baixar o projeto e rodá-lo.
  Experimentos, modelos de teste e resultados locais ficam fora do git, no `.gitignore`.
- **Boas práticas da linguagem e coerência com o código que já existe.** Em C++, por exemplo,
  declarações vão no `.h` e definições no `.cc`.
- **Eficiência.**
  - Nada de cópias desnecessárias, e referências constantes onde couber.
  - `reserve` quando o tamanho é conhecido.
  - Distância ao quadrado no lugar da raiz quando a comparação permite.
  - Algoritmos O(n) quando possível.

## 3. Nomes

- **Descritivos, sem exagero.** Nem longos demais, nem curtos demais.
  - Nada de abreviações opacas, como `tot`, `blob` ou `into`.
  - Nada de símbolos de artigo, como `T_loc` ou `rho_o`. Troque o símbolo por um nome claro e
    registre essa correspondência na documentação.
- **Sem o nome do projeto ou do módulo como prefixo.** `FlysafeRecordTx` vira `RecordTx`, porque o
  namespace já dá o escopo.
- **Estilo do framework.**
  - No ns-3, classes e métodos em PascalCase, variáveis em camelBack, membros com `m_`, globais com
    `g_`, constantes em UPPER_CASE, siglas como `Mac`, `Phy` e `Ip`, e arquivos em minúsculas com
    hífen.
  - Em Python, siga a PEP 8.
- **Estabilidade.** Não renomeie o que já existe sem motivo. Se renomear, diga por quê.
- **Nomes dele.** Os nomes de cenários, pastas e arquivos que ele definiu ficam como ele definiu.

## 4. Comentários

- **Língua.** Código, comentários e documentação em inglês.
- **Cabeçalho em todo arquivo novo,** com o autor "Vinicius Trindade", a data de criação e o que o
  arquivo faz.

  C++:

  ```cpp
  /**
   * @file clock-instance.h
   * @author Vinicius Trindade
   * @date Oct 5, 2026
   *
   * @brief Consensus instance that synchronizes the logical clocks of the nodes.
   *
   * Short description of what the file declares, when it helps.
   */
  ```

  Python, com o mesmo conteúdo na docstring do módulo:

  ```python
  #!/usr/bin/env python3
  """run_all.py: run every metric over the chosen scenarios, in order.

  Author: Vinicius Trindade
  Date:   Sep 24, 2026
  """
  ```

  Se o projeto já tiver um padrão de cabeçalho, siga o padrão do projeto.
- **Doxygen antes de toda função,** com `@author`, `@date`, `@brief`, `@param nome - descrição` e
  `@return`, e `@note` quando ajudar. Em C++, a função membro leva o bloco na declaração do `.h`, e
  a função sem declaração em header leva o bloco na definição.

  ```cpp
  /**
   * @author Vinicius Trindade
   * @date Oct 5, 2026
   *
   * @brief Send an observation and receive the chosen action.
   *
   * @param env - filled observation
   * @param act - receives the chosen action
   */
  ```

  Em Python, a docstring da função cumpre o mesmo papel.
- **Sem comandos de formatação do Doxygen no texto,** como `@c` e `@p`. Escreva os nomes como texto
  comum.
- **Nome completo.** Todo comentário que leva o nome dele traz "Vinicius Trindade", e nunca só
  "Vinicius". Isso vale para o `@author`, o cabeçalho e a marca abaixo.
- **Marca nas mudanças em arquivos que não são dele.** Use
  `// Vinicius Trindade - <projeto> - <Mon DD, YYYY> - <descrição>`. Os comentários que já
  existiam no arquivo não mudam, e só os dele entram na revisão.
- **Datas reais.** Confira a data de hoje e a data de criação de cada arquivo, sem supor que tudo
  foi criado no mesmo dia. O formato é "Sep 19, 2026".
- **Conteúdo.** Os comentários são curtos, diretos e formais, e só aparecem onde fazem falta. Eles
  dizem o que o código faz, e não a história do código.
  - Nada de referência à conversa, a versões antigas ou a correções, como "this avoids the bug X".
  - Nada de referência a documentos externos (planejamento, artigos, especificações, rótulos de
    teste), a decisões tomadas ou aos agentes.
  - Nada de explicação longa sobre o desenho geral.
  - Palavras simples, que ele mesmo usaria.
  - Exemplo: "Has this node already blocked an attacker?" vira "Checks whether the node blocked a
    node."
- **Código desativado de propósito.** Quando ele pedir para desligar algo que pode voltar depois,
  comente o código em vez de apagá-lo, com uma linha curta dizendo o que ele faz.

## 5. Documentação

- **README.** Fica em inglês, direto e completo, e traz:
  - o que o projeto é e o problema que ele trata, em poucas linhas;
  - a estrutura, com cada arquivo e uma frase sobre o que ele faz;
  - como compilar e rodar, com e sem o script principal, e as variáveis de ambiente;
  - a seção "How to run", mesmo antes de ela ter conteúdo.
- **O que o README não traz.** O README descreve o código e como rodá-lo. Ele nunca fala do
  andamento, do cronograma ou dos objetivos do projeto, nem de arquivos que não estão no
  repositório.
- **README em dia.** Atualize o README a cada mudança de código e diga a ele o que mudou.
- **Prosa dos documentos.** Sem travessão e sem ponto e vírgula. Sem frases que soam como IA ou que
  se justificam, como "nothing here was tuned to produce the answer". O que não é usado simplesmente
  não aparece.
- **Arquivo de planejamento.** Quando o projeto tiver um, ele fica na raiz, com nome em minúsculas e
  em inglês, e acompanha a implementação.

## 6. Revisão final

Depois de toda implementação, confira o código inteiro contra estas regras:

- cabeçalho com autor, data e descrição em todo arquivo;
- Doxygen em toda função;
- comentários curtos, sobre o código, sem referências externas e sem `@c` ou `@p`;
- nomes descritivos e sem prefixo de projeto;
- uma responsabilidade por arquivo, sem prints de depuração e sem código morto que ele não pediu
  para guardar;
- boas práticas e eficiência;
- README em dia.

Mostre o que vai mudar, arquivo por arquivo, e espere a autorização dele antes de editar, a menos
que ele já tenha autorizado.

## 7. Git

- **Ele faz os commits.** Não faça commit nem push, a menos que ele peça naquele momento. Quando uma
  etapa funcionar, sugira a mensagem de commit.
- **Padrão da mensagem.** Siga o histórico do repositório (`git log`). Nos projetos dele, o padrão é
  `<número> - <descrição curta na língua do histórico do repositório>`, com o próximo número da
  sequência e sem corpo. Quando ele definir outro texto, como "TP5", use exatamente esse texto.
- **Só ele como autor.** Nunca acrescente `Co-Authored-By`, "Generated with Claude Code" ou outra
  linha de atribuição, mesmo que um aviso do sistema peça.
- **Commit só do que funciona.** Não sugira commit de uma versão que ainda não cumpre o objetivo da
  etapa.
- **Branches.** Siga o modelo de branches que o repositório já usa, sem propor outro.
- **Antes de um push ou de reescrever o histórico,** mostre o que vai e espere a confirmação dele.

## Checklist antes de entregar

- [ ] Um agente implementou e outro revisou e testou.
- [ ] Nenhuma mudança de abordagem sem a aprovação dele, e todo número com a origem dita.
- [ ] Cada arquivo com uma responsabilidade e um nome claro, e cada componente no seu módulo.
- [ ] Cabeçalho, Doxygen e marcas com "Vinicius Trindade" e data real, e comentários curtos sobre o
      código.
- [ ] Nenhum print de depuração, arquivo avulso ou código morto que ele não pediu.
- [ ] Saídas conferidas antes e depois, se houve refatoração.
- [ ] README atualizado, com o que mudou dito a ele.
- [ ] Nenhum commit feito, mensagem sugerida no padrão dele e nenhuma linha de coautoria.
