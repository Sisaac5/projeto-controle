# Controle de Altitude do Parrot Minidrone

Projeto acadêmico desenvolvido para a avaliação da 3ª unidade da disciplina de **Sistemas e Controle de Automação**, do Centro de Informática da Universidade Federal da Paraíba (UFPB).

**Professor:** Augusto de Holanda B. M. Tavares  
**Plataforma:** MATLAB e Simulink — Parrot Minidrone Competition  
**Veículo considerado:** Parrot Mambo  
**Status:** Em desenvolvimento

## Sobre o projeto

O projeto tem como objetivo desenvolver e validar um controlador de altitude para o Parrot Mambo utilizando o método do Lugar Geométrico das Raízes (LGR). A planta de referência é o modelo não linear da fuselagem disponibilizado pela MathWorks no Simulink Support Package for Parrot Minidrones.

O trabalho parte da modelagem da dinâmica vertical do drone nas proximidades da condição de voo pairado (*hover*), em que o empuxo vertical total equilibra o peso do veículo. A partir da identificação dos parâmetros físicos e temporais da planta, busca-se obter um modelo aproximado, compará-lo com o modelo linearizado e projetar um compensador que atenda aos requisitos de desempenho em malha fechada.

Também são investigados os efeitos da dinâmica dos motores e do atraso dos sensores sobre a estabilidade e o ganho admissível do controlador.

## Objetivos

- Estimar e justificar os parâmetros da função de transferência aproximada da altitude.
- Linearizar o modelo não linear do Simulink em torno do ponto de equilíbrio do voo pairado e interpretar seus polos, zeros e ganho DC.
- Comparar graficamente os modelos aproximado e linearizado.
- Projetar um controlador pelo LGR, justificando o posicionamento dos polos e zeros do compensador.
- Avaliar os limites de estabilidade impostos pela defasagem do atuador e pelo atraso do sensor, incluindo o ganho máximo antes da instabilidade.
- Validar o desempenho em malha fechada e comparar as previsões lineares com a simulação não linear.
- Integrar todas as etapas em um único script MATLAB, com resultados gráficos e quantitativos identificáveis.

## Requisitos de desempenho

Conforme o enunciado, o controlador deverá atender às seguintes especificações para um **degrau unitário na referência de altitude**:

| Especificação | Requisito |
| --- | ---: |
| Sobressinal ($M_p$) | $\leq 10\%$ |
| Tempo de acomodação ($t_s$) | $\leq 2\,\text{s}$ |
| Erro em regime permanente ($e_{ss}$) | $\approx 0$ |

A estrutura sugerida no enunciado é um compensador de avanço de fase associado a um PI, ou um compensador de avanço-atraso. A escolha final dependerá dos resultados do projeto pelo LGR.

## Modelo matemático

A dinâmica vertical próxima ao hover é aproximada por um duplo integrador associado à dinâmica do atuador e ao atraso de aquisição do sensor:

$$
G_z(s) \approx \frac{K_z}{s^2(\tau_m s+1)}e^{-T_ds}
$$

Neste modelo, a entrada é a variação do empuxo coletivo comandado em relação ao equilíbrio, em newtons (N), e a saída é a variação da altitude medida pelo sonar, em metros (m), positiva para cima.

### Parâmetros identificados

| Parâmetro | Descrição | Valor adotado | Método de obtenção |
| --- | --- | ---: | --- |
| $m$ | Massa do veículo | 0,063 kg | Parâmetro do modelo Mambo |
| $K_z$ | Ganho da planta | 15,873 kg⁻¹ | Dedução pela segunda lei de Newton |
| $\tau_m$ | Constante de tempo do motor | 72 ms | Estimativa bibliográfica para o Crazyflie 2.1 |
| $T_d$ | Atraso de aquisição do sonar | 5 ms | Análise estrutural e experimento no Simulink |

Substituindo os parâmetros, a planta nominal obtida é:

$$
G_z(s) \approx \frac{15.873}{s^2(0.072s+1)}e^{-0.005s}
$$

O atraso puro é representado computacionalmente por uma aproximação de Padé de segunda ordem, permitindo a aplicação do método do lugar das raízes.

A documentação detalhada da identificação dos parâmetros, incluindo equações, metodologia experimental, resultados e referências, está disponível em [Identificação dos parâmetros](src/module-1/identificacao_parametros.md).

## Etapas de desenvolvimento

| Etapa | Descrição | Situação |
| --- | --- | --- |
| 1 | Modelagem matemática, identificação dos parâmetros e verificações da planta aproximada | Concluída |
| 2 | Linearização do modelo não linear em torno do hover | Integrada ao script principal |
| 3 | Análise comparativa das plantas, LGR não compensado e região de projeto | Integrada ao script principal |
| 4 | Projeto do compensador, análise de estabilidade e desempenho em malha fechada | Integrada ao script principal |
| 5 | Validação não linear e integração de todas as etapas em um único script | Implementada, ensaio no Simulink pendente de verificação |

O script principal usa a planta aproximada para o projeto do compensador e a planta linearizada para uma segunda previsão. A etapa 5 compara ambas com o modelo não linear do Parrot Mambo.

## Organização do repositório

- `main.m` integra as cinco etapas em uma única execução.
- `src/module-1/` a `src/module-5/` contêm as funções e a documentação de cada etapa.
- `results/` recebe o gráfico, as métricas e as séries temporais após o ensaio. É gerada a cada execução e está no `.gitignore`.

### Planta de projeto

O grupo adotou **`G = Gz_apx`**. A `Gz_lin` obtida na etapa 2 é um duplo integrador puro (`15.873/s²`): a linearização usa a força como entrada e a posição real como saída, então não contém o polo do motor nem o atraso do sensor. Com ela, a análise de limite de ganho exigida pelo enunciado ficaria sem objeto. A `Gz_lin` continua sendo calculada e entra na etapa 5 como segunda previsão linear, com o atraso reintroduzido por Padé.

### Estrutura de controle

`r → F → (+) → C → G → y`, com realimentação unitária. O prefiltro `F` fica fora da malha e cancela, na transferência da referência, o zero que o avanço de fase introduz. Sem ele o sobressinal fica em torno de 36%.

## Como executar

### Pré-requisitos

- MATLAB (ambiente utilizado: R2026b).
- Simulink.
- Control System Toolbox.
- Simulink Control Design, para linearização e projeto de controle integrado ao Simulink.
- Simulink Support Package for Parrot Minidrones e as dependências exigidas pelo modelo de referência, incluindo as toolboxes de processamento de sinais, visão computacional e os componentes aeroespaciais utilizados pelo exemplo.

### Executar a etapa de modelagem

Com o diretório do repositório aberto no MATLAB e o arquivo `etapa1_modelo.m` na pasta `src/module-1/`, execute:

```matlab
addpath('src/module-1');
[Gz_apx, Kz, tau_m, Td] = etapa1_modelo();
```

A função retorna a planta aproximada com Padé de segunda ordem e os três parâmetros identificados. A execução da etapa de modelagem não depende de executar o modelo completo do drone.

### Executar as cinco etapas

Execute `main.m` pelo botão **Run** do editor. O script localiza os módulos e a pasta de resultados a partir do seu próprio caminho, e cuida sozinho do projeto Parrot.

> **Sobre o projeto Parrot.** `parrotMinidroneCompetitionStart` cria uma **cópia nova e completa** do projeto a cada chamada, acumulando pastas de centenas de MB. Por isso o `main.m` procura primeiro uma cópia já existente (em `~/MATLAB/Projects/examples/parrotMinidroneCompetition*`) e a abre com `openProject`. Só recorre ao `parrotMinidroneCompetitionStart` quando nenhuma cópia é encontrada. Se o projeto já estiver aberto, nada é feito.

Ao final, o script abre o **Control System Designer** (`rltool`) já carregado com a planta, o compensador e o prefiltro, na vista do lugar das raízes, para a verificação interativa pedida no enunciado. Em execução sem interface gráfica (`matlab -batch`), essa etapa é pulada e o comando equivalente é impresso.

Note que abrir o projeto Parrot **muda o diretório de trabalho** do MATLAB. Qualquer arquivo salvo depois disso com caminho relativo vai parar na pasta do projeto.

O ensaio usa o modo `robusto` da etapa 4, aplica um degrau de +1 m após 0,5 s de hover e acompanha a resposta por 8 s. Um modelo temporário conecta o ambiente do projeto à referência `nonlinearAirframe`, distribui o empuxo entre os quatro motores e aplica os limites de comando de `Vehicle.Motor`. A realimentação usa a altitude incremental extraída de `-X_ned(3)`, com o atraso de uma amostra de 5 ms identificado para o sonar. O ensaio representa o movimento vertical em voo nivelado e usa a dinâmica de motor própria do airframe.

O gráfico `results/etapa5_altitude.png` compara as três respostas de altitude medida. A previsão linearizada inclui o atraso de medição em Padé e o motor instantâneo do airframe. A previsão aproximada inclui também o polo de 72 ms. O arquivo `etapa5_series.csv` registra a altitude real e a medida no ensaio, as previsões e a ocorrência de saturação. Em `etapa5_metricas.csv`, a aprovação requer sobressinal de até 10%, entrada definitiva na faixa de ±2% até 2 s dentro do horizonte simulado e erro absoluto inferior a 1 mm durante todo o último segundo. Esse último critério estima o erro estacionário em uma janela finita. Os resultados numéricos do modelo não linear dependem da execução no MATLAB/Simulink.

## Limitações do modelo

A constante de tempo de 72 ms foi adotada com base em um estudo do Crazyflie 2.1 e não representa uma medição física do motor do Parrot Mambo. O atraso de 5 ms foi identificado no caminho de aquisição do sonar em uma simulação adaptada para o experimento, sem incluir a dinâmica do estimador de altitude ou eventuais latências do hardware real.

As verificações já realizadas comprovam a consistência matemática da implementação, mas não substituem a comparação com a planta linearizada nem a validação do controlador no modelo não linear. Para essas etapas, deve-se utilizar uma cópia preservada do modelo de referência, sem as alterações temporárias do experimento de identificação do sensor.

## Referências

- Tavares, A. H. B. M. *Avaliação da 3ª unidade — Projeto*. Sistemas e Controle de Automação, UFPB, 4 de novembro de 2026. Enunciado da atividade.
- MathWorks. *Parrot Minidrone Competition*, modelo do Simulink Support Package for Parrot Minidrones.
- Eschmann, J.; Albani, D.; Loianno, G. [Data-Driven System Identification of Quadrotors Subject to Motor Delays](https://arxiv.org/html/2404.07837v2), 2024.
