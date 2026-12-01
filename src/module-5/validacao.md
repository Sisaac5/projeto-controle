# Etapa 5: Validação não linear e integração

Arquivo: `etapa5_validacao.m`
Uso: `[metricas, Kmax] = etapa5_validacao(Gz_apx, Gz_lin, C, F, Kz, Td, pasta);`
Chamada pelo `main.m`, que executa as cinco etapas em uma única execução.

## Resumo

A etapa 5 monta, por código, um banco de ensaio no Simulink que fecha a malha de altitude em torno do airframe não linear do Parrot Mambo, aplica um degrau unitário na referência e compara o resultado com duas previsões lineares. Também calcula os polos de malha fechada e o ganho máximo antes da instabilidade.

## Resultados medidos

| Modelo | Mp | ts (2%) | Erro no último segundo | Atende |
|---|---:|---:|---:|:---:|
| Aproximado (`Gz_apx`) | 0,0002% | 1,040 s | 6,02e-13 m | sim |
| Linearizado com atraso (`Gz_lin`·Padé) | 1,262% | 1,160 s | 7,41e-09 m | sim |
| **Não linear (Simulink)** | **1,232%** | **1,155 s** | **7,67e-08 m** | **sim** |

Comando por rotor entre 162,93 e 451,71, contra limites de 10 a 500. **Saturação em 0,00% das amostras.**

Ganho máximo antes da instabilidade: **9,60× o projetado** (19,6 dB de margem), em faixa única e contínua.

## Por que o não linear bate tão bem com o linear

As três curvas são quase indistinguíveis. Isso **não** é óbvio, e vale entender o motivo antes da arguição.

**1. O ensaio fica dentro da região de validade da linearização.** O degrau é de 1 m em torno do hover, com atitude praticamente horizontal. Os ângulos permanecem pequenos, então os termos de acoplamento entre eixos — que são o que a linearização descarta — quase não são excitados.

**2. Não houve saturação.** O comando por rotor variou de 162,93 a 451,71, e os limites do motor são 10 e 500. A saturação é a não linearidade mais forte da malha e simplesmente não foi atingida. Com um degrau maior, ou com um compensador mais agressivo, ela apareceria e o não linear passaria a divergir do linear — tipicamente com mais sobressinal e tempo de acomodação maior, porque durante a saturação a malha fica efetivamente aberta.

**3. O empuxo é proporcional a ω², mas isso foi linearizado no ponto certo.** O bloco de conversão comando → empuxo usa raiz quadrada com sinal. Perto do hover, a linearização dessa curva é boa, e o fator `thrustToMotorCommand/4` aplicado no banco de ensaio é exatamente o que a etapa 2 mediu em voo pairado (0,6180 N totais = m·g).

## Onde o não linear ainda difere

Comparando a coluna "Linearizado com atraso" com a "Não linear": Mp de 1,262% contra 1,232% e ts de 1,160 s contra 1,155 s. A diferença é da ordem de 3% no sobressinal. As fontes:

- **Discretização.** O airframe roda com `ode3` e passo fixo de 5 ms, enquanto a previsão linear é contínua. O `Unit Delay` no caminho de medida representa a amostragem do sonar.
- **Dinâmica de atitude.** O modelo não linear integra os seis graus de liberdade. Mesmo com comando puramente vertical e simétrico, há transitórios numéricos minúsculos nos outros eixos.
- **Aproximação de Padé.** A previsão linear representa o atraso por Padé de ordem 2, que é exato só até certa frequência; o modelo não linear tem o atraso real da amostragem.

O modelo "Aproximado" tem sobressinal praticamente nulo (0,0002%) porque o compensador foi projetado exatamente sobre ele — é a previsão de projeto, não uma previsão independente.

## O que o ensaio contém

O banco de ensaio é construído em tempo de execução, sem `.slx` versionado:

| Elemento | Implementação |
|---|---|
| Referência | `Step` unitário em t = 0,5 s |
| Prefiltro | `F` da etapa 4, como `Transfer Fcn` |
| Compensador | `C` da etapa 4, como `Transfer Fcn` |
| Empuxo de equilíbrio | `Bias` de `9.81/Kz` = 0,6180 N = m·g |
| Conversão para comando | ganho `thrustToMotorCommand/4` |
| Limites do motor | `Saturation` com `minLimit` e `maxLimit` reais |
| Sentidos dos rotores | ganho `[1 -1 1 -1]`, element-wise, vetor **linha** |
| Planta | `Model` referenciando `nonlinearAirframe` |
| Medida | `X_ned(3)`, ganho −1, `Unit Delay` de `Td` |

A altitude inicial é lida com uma simulação de `StopTime = 0` e removida por um `Bias`, de modo que o ensaio meça o **incremento** sobre o hover. Antes do degrau, o desvio é verificado com `assert` e precisa ser menor que 1e-3 m.

## Sobre o vetor de sentidos

A porta de motores do `nonlinearAirframe` espera um vetor **linha** `[1x4]`. Duas armadilhas:

- ganho coluna `[1;-1;1;-1]` com `Matrix(K*u)` produz `[4x1]` e o modelo não compila;
- ganho linha `[1 -1 1 -1]` com `Matrix(K*u)` também falha, porque a entrada é escalar e o produto matricial não é definido.

A forma correta é ganho linha com `Element-wise(K.*u)`, que difunde o escalar sobre a linha.

## Saídas geradas

Em `results/`, criada automaticamente e ignorada pelo Git:

| Arquivo | Conteúdo |
|---|---|
| `etapa5_altitude.png` | as três respostas ao degrau sobrepostas |
| `etapa5_metricas.csv` | a tabela de especificações medidas |
| `etapa5_series.csv` | séries temporais completas, com comando e flag de saturação |

## Limitações

- O ensaio cobre **um** degrau de 1 m a partir do hover. Não testa degraus grandes, perturbações, nem referências em rampa.
- Como não houve saturação, o ensaio **não** demonstra o comportamento da malha nessa condição. Um teste com degrau maior seria uma validação mais exigente.
- O ambiente é ar parado, sem vento nem efeito solo.
- O `Kmax` é calculado sobre a planta de projeto `Gz_apx`, não sobre o modelo não linear.

## Perguntas orais que devo dominar

| Pergunta | Resposta curta |
|---|---|
| Como achar o ganho máximo? | Varrer um multiplicador sobre `C·G` e achar onde os polos de `feedback(k·L,1)` cruzam o eixo imaginário. Aqui: 9,60×, faixa única, sem limite inferior. O `allmargin` confirma, mas devolve também uma margem espúria vinda dos polos de Padé. |
| Por que a simulação não linear difere da linear? | Saturação dos motores, empuxo proporcional a ω², acoplamento entre eixos e discretização. Neste ensaio quase não diferem porque o degrau é pequeno e **não houve saturação**. |
| O que faria elas divergirem? | Um degrau maior ou um ganho mais alto levariam o comando aos limites de 10 a 500; durante a saturação a malha fica efetivamente aberta e o sobressinal cresce. |
| Por que o erro em regime é nulo sem PI? | A planta é tipo 2 (dois integradores), então o erro ao degrau já é zero sem integrador adicional. |
