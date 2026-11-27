# Etapa 1 — Modelagem e identificação dos parâmetros de altitude do Parrot Mambo

## 1. Objetivo

Obter um modelo aproximado em tempo contínuo para a dinâmica vertical do Parrot Mambo, próximo à condição de voo pairado (*hover*), para posterior projeto do controlador pelo Lugar Geométrico das Raízes (LGR).

A estrutura adotada para a planta é:

$$
G_z(s) \approx \frac{K_z}{s^2(\tau_m s+1)}e^{-T_ds}.
$$

- **Entrada:** variação do empuxo coletivo comandado em relação ao equilíbrio, em newtons (N).
- **Saída:** variação da altitude medida pelo sonar, em metros (m), positiva para cima.
- **Hipóteses:** pequenas perturbações em torno do hover, orientação aproximadamente horizontal, massa constante, desprezo do arrasto vertical e dos acoplamentos com os outros eixos. O estimador de altitude não está incluído.

### Resumo dos parâmetros

| Símbolo | Descrição | Valor adotado | Origem |
|---|---|---:|---|
| $m$ | Massa do Mambo | 0,063 kg | Arquivo `tasks/vehicleVars.m` do modelo |
| $g$ | Aceleração da gravidade | 9,81 m/s² | Valor convencional adotado |
| $K_z$ | Ganho da dinâmica vertical | 15,8730 kg⁻¹ | Dedução pela segunda lei de Newton |
| $\tau_m$ | Constante de tempo do motor | 0,072 s | Estimativa bibliográfica para o Crazyflie 2.1 |
| $T_s$ | Passo de integração do modelo | 0,005 s | Configuração do solver e workspace |
| $T_d$ | Atraso de aquisição do sonar | 0,005 s | Análise estrutural e resposta ao degrau em simulação |
| $n$ | Ordem da aproximação de Padé | 2 | Escolha de modelagem do grupo, verificada por Bode |

Os três parâmetros principais foram obtidos por métodos diferentes: dedução física ($K_z$), referência bibliográfica ($\tau_m$) e identificação em simulação ($T_d$). Nenhuma constante temporal foi medida no hardware físico do Mambo.

## 2. Ganho da planta vertical ($K_z$)

### 2.1. Identificação da massa

O modelo `parrotMinidroneCompetition` da MathWorks possui o script `tasks/vehicleVars.m`, no qual a massa depende do veículo selecionado. Para o Mambo, foi identificado o valor:

```matlab
Vehicle.Airframe.mass = 0.063;
```

O modelo utilizado foi confirmado como Mambo no diagrama principal do Simulink. O valor da massa corresponde ao parâmetro nominal do modelo, e não a uma pesagem de um drone físico.

### 2.2. Equação do movimento vertical

Adotando a altitude positiva para cima, a componente vertical do empuxo total $F$ se opõe ao peso. Para o drone horizontal:

$$
m\ddot z = F-mg.
$$

Na condição de equilíbrio, a velocidade e a aceleração verticais são nulas. Portanto:

$$
F_{hover}=mg=0.063\cdot9.81=0.61803\;\mathrm{N}.
$$

Assumindo distribuição uniforme entre os quatro motores:

$$
F_{motor,hover}=\frac{mg}{4}=0.1545075\;\mathrm{N}.
$$

Esses valores são calculados, não medidos.

### 2.3. Modelo de pequenas perturbações

Definindo $F=F_{hover}+\Delta F$ e $z=z_{hover}+\Delta z$, a equação incremental se reduz a:

$$
m\Delta\ddot z=\Delta F.
$$

Aplicando a transformada de Laplace com condições iniciais incrementais nulas:

$$
ms^2\Delta Z(s)=\Delta F(s).
$$

Logo:

$$
G_{fuselagem}(s)=\frac{\Delta Z(s)}{\Delta F(s)}=\frac{1}{ms^2}=\frac{K_z}{s^2}.
$$

O ganho calculado é:

$$
\boxed{K_z=\frac{1}{0.063}=15.87301587\;\mathrm{kg}^{-1}}.
$$

```matlab
m = 0.063;
g = 9.81;
F_hover = m*g;
F_motor_hover = F_hover/4;
Kz = 1/m;
s = tf('s');
G_fuselagem = Kz/s^2;
```

**Convenção de sinais e unidades:** no Simulink, a posição vertical `X_ned(3)` utiliza a convenção NED (eixo vertical positivo para baixo). Por isso, a altitude utilizada aqui é $z=-X_{ned}(3)$. O ganho $1/m$ vale para a entrada de força coletiva em N, não para PWM, velocidade angular ou comando digital bruto de um único motor. Uma comparação com a linearização deve converter essas entradas, quando necessário.

## 3. Constante de tempo do motor ($\tau_m$)

### 3.1. Investigação do atuador simulado

Foi inspecionado o caminho do comando dos motores até a geração de força no modelo `nonlinearAirframe`:

```text
Motor Commands → MotorsToW → For Each Subsystem / Rotor Dynamics → Soma das forças
```

O bloco `MotorsToW` contém operações algébricas, incluindo ganhos, saturação e raiz quadrada com sinal. O subsistema `Rotor Dynamics` calcula forças e momentos associados aos rotores. Não foi identificado, no caminho inspecionado, um estado próprio que descreva a aceleração temporal do motor.

Foram realizados testes preliminares de degrau nos comandos dos motores com as condições do corpo mantidas constantes. Após os ajustes de sinais e dimensões dos vetores, observou-se mudança abrupta na velocidade angular e na força individual de rotor antes do somatório. A força observada passou aproximadamente de −0,0675 N para −0,0743 N, sem transitório exponencial visível na escala utilizada.

![Resposta da força individual do rotor](images/motor_forca_individual.png)

A análise estrutural e o teste indicam que a dinâmica própria do motor pode ser tratada como desprezível no modelo simulado:

$$
\tau_{m,Simulink}\approx0\;\mathrm{s}.
$$

Essa conclusão é uma idealização apoiada em evidência preliminar: o teste do empuxo total não foi concluído, e o gráfico não permite excluir uma dinâmica muito rápida abaixo da resolução de observação. Não significa que o motor físico tenha constante de tempo nula.

### 3.2. Modelo de primeira ordem e significado físico

Um atuador real possui inércia e não modifica instantaneamente a velocidade de rotação. Para representar essa dinâmica, adota-se um modelo de primeira ordem de ganho unitário entre o empuxo coletivo comandado e o efetivamente produzido:

$$
G_m(s)=\frac{1}{\tau_ms+1}.
$$

Em uma resposta ao degrau sem atraso puro, a constante de tempo corresponde ao tempo necessário para percorrer aproximadamente 63,2% da variação final:

$$
F(t)=F_0+(F_f-F_0)\left(1-e^{-(t-t_0)/\tau_m}\right),\quad t\geq t_0.
$$

Como o empuxo é aproximadamente proporcional ao quadrado da velocidade angular, $F_i=b\omega_i^2$, sua linearização em torno de uma rotação não nula $\omega_{i0}$ resulta em:

$$
\Delta F_i\approx 2b\omega_{i0}\Delta\omega_i.
$$

Assim, sob a hipótese de pequenas perturbações e motores semelhantes, a constante de tempo da velocidade pode ser utilizada como aproximação da constante de tempo do empuxo. O ganho estático de conversão é absorvido pela escolha de uma entrada já expressa em N.

### 3.3. Estimativa bibliográfica

Como não foi possível identificar uma constante positiva no modelo simulado nem realizar ensaios no motor físico do Mambo, adotou-se uma referência científica para outro minidrone.

Eschmann, Albani e Loianno (2024), em *Data-Driven System Identification of Quadrotors Subject to Motor Delays*, modelam a velocidade dos motores como um sistema de primeira ordem (equação 10) e identificam a constante temporal do Crazyflie 2.1 a partir de dados de voo. Na seção IV-A e na Figura 2, o método de estimação encontra o ótimo em 0,072 s. Os autores também comparam esse resultado com outras referências:

| Referência discutida no artigo | Constante de tempo |
|---|---:|
| Estudo anterior | 65 ms |
| Identificação de Eschmann et al. | 72 ms |
| Leitura da resposta ao degrau do fabricante | ≈ 73 ms |

A proximidade entre esses resultados justifica o uso de 72 ms como referência inicial. Entretanto, o Crazyflie 2.1 e o Mambo têm características físicas diferentes; a extrapolação é uma hipótese de engenharia, não uma identificação específica do Mambo.

$$
\boxed{\tau_m=0.072\;\mathrm{s}}.
$$

$$
G_m(s)=\frac{1}{0.072s+1},\qquad p_m=-\frac{1}{0.072}\approx-13.889\;\mathrm{s}^{-1}.
$$

```matlab
tau_m_simulink = 0;     % Idealizacao do modelo original
tau_m = 0.072;          % Referencia bibliografica, Crazyflie 2.1
G_motor = 1/(tau_m*s + 1);
```

Para avaliar a influência dessa hipótese sobre o controlador, sugere-se variar $\tau_m$ entre 50 e 100 ms em uma análise de sensibilidade. Essa faixa é uma proposta de teste, não um intervalo de confiança nem uma especificação do fabricante.

## 4. Atraso de aquisição do sensor ($T_d$)

### 4.1. Análise estrutural

Foi investigada a variante `Sensors (Dynamics)`, correspondente a `VSS_SENSORS = 1`, seguindo a aquisição do sonar desde o barramento `States` até a saída do sensor:

```text
States → Memory1 → Sensor System → IMU_Pressure
       → seleção de X_ned(3) → Gain (-1) → Saturation → single
       → HAL_acquisition_creator / HAL_ultrasound_SI_creator
       → Rate Transition2 → altitude medida
```

O bloco `Memory1` retorna a entrada do instante anterior. Sua opção `Inherit sample time` está habilitada.

![Parâmetros de Memory1](images/memory_block.png)

O caminho do sonar dentro de `IMU_Pressure` é formado por seleção da posição vertical, inversão do sinal, saturação, conversão de tipo e empacotamento da medição em um barramento HAL. Não foram identificados atrasos adicionais explícitos nesse caminho.

![Caminho do sonar e do barômetro](images/imu_pressure.png)

O `Rate Transition2` possui saída com período `Ts`, integridade dos dados e transferência determinística habilitadas. Essa configuração, isoladamente, não garante ausência de atraso adicional; por isso foi realizado um teste de ponta a ponta.

![Parâmetros de Rate Transition2](images/rate_transition.png)

### 4.2. Verificação dos tempos de amostragem

Foram consultados o solver e os tempos compilados dos blocos:

```matlab
modelo = 'parrotMinidroneCompetition';
base = [modelo '/Sensors Model/Sensors (Dynamics)'];

get_param(modelo, 'SolverType')
get_param(modelo, 'Solver')
get_param(modelo, 'FixedStep')
Ts

get_param([base '/Memory1'], 'CompiledSampleTime')
get_param([base '/Sensor System/IMU_Pressure'], 'CompiledSampleTime')
get_param([base '/Sensor System/Rate Transition2'], 'CompiledSampleTime')
```

| Consulta | Resultado |
|---|---|
| `SolverType` | `Fixed-step` |
| `Solver` | `ode3` |
| `FixedStep` | `Ts` |
| `Ts` | 0,005 s |
| `Memory1` | `[0.005 0]` |
| `IMU_Pressure` | `[0.005 0]` e `[Inf 0]` |
| `Rate Transition2` | `[0.005 0]` |

O segundo elemento do vetor representa o offset de amostragem; `Inf` identifica sinais constantes, não um atraso infinito. Os tempos discretos observados correspondem a uma frequência de 200 Hz.

Como `Memory1` executa a cada 5 ms, a hipótese inicial era um atraso de uma amostra:

$$
T_{Memory}=T_s=0.005\;\mathrm{s}.
$$

### 4.3. Experimento de resposta ao degrau

Para verificar o atraso efetivo do caminho completo, realizou-se um experimento em uma cópia de teste do projeto em 27/11/2026. Foi aplicado um degrau artificial no campo `X_ned` do barramento `States`, antes do `Memory1`, usando um bloco `Bus Assignment`. Os demais campos do barramento foram preservados.

| Configuração | Valor |
|---|---|
| Step time | 0,100 s |
| Initial value | `[0; 0; -0.5]` m |
| Final value | `[0; 0; -0.6]` m |
| Sample time | 0,005 s |
| Stop time | 0,200 s |
| Solver | `ode3`, passo fixo de 0,005 s |

A entrada negativa segue a convenção NED e corresponde a uma mudança de altitude de 0,5 m para 0,6 m.

**Pontos de observação:**

- Scope 1: saída do `Step`, antes do `Memory1`.
- Scope 2: saída de um `Bus Selector` que extrai `HAL_ultrasound_SI.altitude`, depois do `Rate Transition2`.

Para viabilizar a execução da cópia de teste, foram desativadas as visualizações, substituídas as saídas da câmera por constantes compatíveis e inserido um `Unit Delay` na linha `Actuators` para interromper um loop algébrico. O atraso adicional dos atuadores não pertence ao caminho entre o degrau artificial e a medição do sonar. Essas modificações não devem ser mantidas na planta original destinada à validação do voo e à linearização.

### 4.4. Resultados do experimento

**Scope 1 — posição vertical aplicada:**

![Entrada do experimento](images/scope_entrada.png)

A terceira coordenada muda de −0,5 m para −0,6 m em 0,100 s.

**Scope 2 — altitude medida pelo sonar:**

![Saída do sonar](images/scope_sonar.png)

A altitude medida muda de 0,5 m para 0,6 m aproximadamente em 0,105 s, sem transitório gradual visível.

| Sinal | Instante da mudança | Altitude equivalente |
|---|---:|---|
| Entrada (Scope 1, sinal vertical invertido) | 0,100 s | 0,5 → 0,6 m |
| Saída (Scope 2) | ≈ 0,105 s | 0,5 → 0,6 m |

O atraso é estimado pela diferença entre os instantes de mudança:

$$
T_d=t_{saida}-t_{entrada}\approx0.105-0.100=0.005\;\mathrm{s}.
$$

$$
\boxed{T_d=5\;\mathrm{ms}}.
$$

O resultado corrobora a hipótese estrutural de uma amostra de atraso, sem atraso adicional observável no `Rate Transition2` nas condições do teste. Os instantes foram obtidos por leitura visual dos Scopes; não houve exportação das amostras para confirmação numérica. A resolução temporal do experimento é de 5 ms.

### 4.5. Representação matemática do atraso

O atraso puro desloca a medição no tempo sem alterar sua amplitude:

$$
z_{medido}(t)=z_{real}(t-T_d),\qquad G_{sensor}(s)=e^{-T_ds}.
$$

```matlab
Td = 0.005;
G_sensor = tf(1, 1, 'IODelay', Td);
```

O valor corresponde à aquisição simulada do sonar, não ao atraso físico do hardware. Também não inclui a defasagem dos filtros Butterworth ou do filtro de Kalman do estimador de altitude. Esses efeitos precisam ser considerados separadamente se a saída da planta de referência for a altitude estimada pelo controlador.

## 5. Aproximação de Padé e função de transferência final

A aproximação racional de Padé de segunda ordem foi adotada para permitir a aplicação do LGR:

$$
e^{-T_ds}\approx\frac{T_d^2s^2-6T_ds+12}{T_d^2s^2+6T_ds+12}.
$$

Substituindo $T_d=0.005$ s:

$$
G_{sensor,Padé}(s)=\frac{s^2-1200s+480000}{s^2+1200s+480000}.
$$

A planta com atraso puro é:

$$
\boxed{G_z(s)\approx\frac{15.87301587}{s^2(0.072s+1)}e^{-0.005s}}.
$$

A planta racional utilizada no projeto é:

$$
G_{z,apx}(s)=\frac{15.87301587(s^2-1200s+480000)}{s^2(0.072s+1)(s^2+1200s+480000)}.
$$

```matlab
s = tf('s');
Kz = 1/0.063;
tau_m = 0.072;
Td = 0.005;

G_fuselagem = Kz/s^2;
G_motor = 1/(tau_m*s + 1);
G_sensor = tf(1, 1, 'IODelay', Td);
G_sensor_pade = pade(G_sensor, 2);
Gz_apx = G_fuselagem * G_motor * G_sensor_pade;
```

O artefato `etapa1_modelo.m` (versão 0.5) implementa essa composição e pode ser executado com:

```matlab
[Gz_apx, Kz, tau_m, Td] = etapa1_modelo();
```

## 6. Verificações realizadas

Esta seção registra as verificações posteriores à estimação dos parâmetros; elas não substituem a comparação com a planta de referência.

| Verificação | Resultado |
|---|---|
| Coeficientes da função de transferência | Compatíveis com a dedução matemática |
| Polos da fuselagem | Dois polos na origem |
| Polo do motor | −13,8889 s⁻¹ |
| Polos de Padé | −600 ± j346,410 s⁻¹ |
| Zeros de Padé | +600 ± j346,410 s⁻¹ |
| `isstable(Gz_apx)` | `false`, conforme esperado em malha aberta |
| Magnitude de Padé | Igual à do atraso puro |
| Fase de Padé | Erro inferior a 1° até aproximadamente 344,49 rad/s |

Os zeros no semiplano direito pertencem à aproximação do atraso. O limite de 1° é um critério adotado para a análise, e não uma exigência de desempenho do professor. O valor de 344,49 rad/s é obtido teoricamente da diferença de fase entre o atraso puro e Padé de ordem 2.

![Resposta ao degrau de 0,01 N](images/resposta_degrau.png)

O degrau de 0,01 N corresponde a cerca de 1,6% do empuxo de equilíbrio. O crescimento da altitude em malha aberta é esperado pelos dois integradores. A resposta teórica não inclui limites de voo nem demonstra estabilidade em malha fechada.

![Comparação de Bode](images/bode_pade.png)

![Erro de fase da aproximação](images/erro_fase_pade.png)

A verificação matemática e a comparação com o atraso puro demonstram consistência interna da implementação. A fidelidade do modelo em relação ao Simulink original e ao drone físico ainda não foi demonstrada. A comparação com a planta linearizada em torno do hover é a próxima etapa; deve usar entradas, saídas, unidades e convenções de sinais equivalentes. Como a dinâmica de 72 ms foi adicionada por hipótese bibliográfica, também é útil comparar a linearização com a versão de motor ideal ($\tau_m=0$).

## 7. Referências e fontes

1. ESCHMANN, J.; ALBANI, D.; LOIANNO, G. *Data-Driven System Identification of Quadrotors Subject to Motor Delays*. 2024. arXiv:2404.07837v2. Equação (10), seção IV-A e Figura 2. Disponível em: <https://arxiv.org/html/2404.07837v2>.
2. MathWorks. Projeto de exemplo `parrotMinidroneCompetition`, variante Mambo. Arquivo local `tasks/vehicleVars.m`, subsistema `nonlinearAirframe` e subsistema `Sensors (Dynamics)`, inspecionados durante o desenvolvimento.
3. MathWorks. [Memory — Simulink](https://www.mathworks.com/help/simulink/slref/memory.html).
4. MathWorks. [Rate Transition — Simulink](https://www.mathworks.com/help/simulink/slref/ratetransition.html).
5. MathWorks. [pade — Time-delay approximation](https://www.mathworks.com/help/control/ref/dynamicsystem.pade.html).
6. Registros experimentais próprios: capturas dos Scopes, configurações dos blocos e saídas do MATLAB, incluídos na pasta `images/` da documentação.
