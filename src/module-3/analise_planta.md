# Etapa 3: Análise da planta e região de projeto

Arquivo: `etapa3_planta.m`
Uso: `[zeta, sigma] = etapa3_planta(G);`

## Resumo

A etapa 3 traça o lugar das raízes da planta **não compensada**, mostra por que apenas um ganho proporcional não atende às especificações, converte os requisitos de desempenho na região do plano $s$ onde os polos de malha fechada devem ficar, e analisa como a defasagem do atuador ($\tau_m$) e o atraso do sensor ($T_d$) limitam o ganho utilizável.

Resultados para a planta provisória ($K_z = 15{,}873$, $\tau_m = 0{,}072$ s, $T_d = 0{,}005$ s):

| Grandeza | Valor |
|---|---:|
| $\zeta$ mínimo | 0,5912 |
| $\sigma$ mínimo | 2,0000 rad/s |
| $\omega_n$ mínimo | 3,3832 rad/s |
| Abertura do cone | 53,76° |
| Polo dominante alvo $s_d$ | $-2{,}0000 \pm 2{,}7288j$ |
| $\angle G(s_d)$ | $+93{,}81°$ |
| $\lvert G(s_d)\rvert$ | 1,595 |
| Fase que o compensador precisa fornecer | $+86{,}19°$ |

## 1. Conversão das especificações

### Sobressinal → amortecimento

Para um sistema de segunda ordem subamortecido, o sobressinal depende **só** do amortecimento:

$$M_p = e^{-\zeta\pi/\sqrt{1-\zeta^2}} \quad\Longrightarrow\quad \zeta = \frac{\lvert\ln M_p\rvert}{\sqrt{\pi^2+\ln^2 M_p}}$$

Com $M_p \le 10\%$:

$$\zeta \ge \frac{2{,}3026}{\sqrt{9{,}8696+5{,}3019}} = \frac{2{,}3026}{3{,}8951} = 0{,}5912$$

No plano $s$, isso é um **cone** centrado no eixo real negativo, com semiabertura $\beta = \arccos(0{,}5912) = 53{,}76°$. Polos dentro do cone têm amortecimento maior que o mínimo.

### Tempo de acomodação → parte real

A envoltória da resposta decai como $e^{-\zeta\omega_n t}$. Pelo critério de 2%:

$$t_s \approx \frac{4}{\zeta\omega_n} = \frac{4}{\sigma} \quad\Longrightarrow\quad \sigma = \zeta\omega_n \ge \frac{4}{t_s} = \frac{4}{2} = 2{,}0\ \text{rad/s}$$

No plano $s$, é um **semiplano**: $\operatorname{Re}(s) \le -2$. Quanto mais à esquerda, mais rápido o decaimento.

> Adotamos o critério de 2% ($4/t_s$). Com o critério de 5% seria $3/t_s = 1{,}5$ rad/s, menos exigente. A escolha está declarada no código e deve ser a mesma usada pelo M5 no `stepinfo`, senão as métricas medidas não baterão com a região projetada.

### Região de projeto

A região é a **interseção** das duas condições:

$$\operatorname{Re}(s) \le -2 \qquad\text{E}\qquad \lvert\operatorname{Im}(s)\rvert \le \lvert\operatorname{Re}(s)\rvert\tan(53{,}76°)$$

Daí $\omega_n \ge \sigma/\zeta = 3{,}3832$ rad/s. O vértice da região é o polo dominante alvo:

$$s_d = -\sigma + j\sigma\tan\beta = -2{,}0000 + 2{,}7288j$$

É o ponto da região com resposta mais lenta e menos amortecida que ainda cumpre as duas especificações — ou seja, o alvo "de mínimo esforço" para o M4.

## 2. Por que ganho proporcional não basta

### O argumento do duplo integrador

A planta tem **dois polos na origem**. O lugar das raízes parte deles a $\pm 90°$, e a condição de ângulo não depende de $K$: o ganho só percorre o lugar geométrico, nunca o desloca.

Para o duplo integrador **puro** ($K_z/s^2$), os dois ramos sobem e descem exatamente **sobre o eixo imaginário**. Os polos de malha fechada ficam em $s = \pm j\sqrt{K K_z}$ para todo $K > 0$: amortecimento $\zeta = 0$, oscilação sustentada, $M_p \approx 100\%$. Aumentar $K$ só muda a frequência da oscilação, nunca o amortecimento.

### Com o motor e o atraso, fica pior

Acrescentando o polo do motor em $-1/\tau_m = -13{,}89$ e os polos/zeros de Padé, os ramos que saem da origem **curvam para o semiplano direito**. A malha fechada passa de marginalmente estável para **instável para todo $K > 0$**. Verificação numérica do script:

| $K$ | menor $\zeta$ de malha fechada | $\max\operatorname{Re}(\text{polo})$ |
|---:|---:|---:|
| 0,01008 | $-0{,}0154$ | $+6{,}148\times10^{-3}$ |
| 1,015 | $-0{,}1389$ | $+0{,}5372$ |
| 102,3 | $-0{,}4200$ | $+10{,}61$ |

Os valores de $K$ são os pontos mais próximos da varredura logarítmica (`logspace(-4, 6, 600)`), que é o que o script imprime.

Em nenhum ganho o amortecimento chega perto dos 0,5912 exigidos — ele é sempre **negativo**.

> **Nota sobre a implementação.** A classificação de estabilidade usa o **amortecimento**, não a parte real. A parte real escala com $K$ e com a frequência dos polos de Padé (~600 rad/s), de modo que qualquer tolerância absoluta seria arbitrária: ganhos pequenos produzem partes reais positivas mas minúsculas, que uma tolerância frouxa classificaria erroneamente como "marginalmente estável". O amortecimento é adimensional e não tem esse problema.

### Conclusão para o M4

Como nenhum $K$ resolve, é preciso **acrescentar zeros** que puxem os ramos para a esquerda — avanço de fase. A quantidade necessária sai da condição de ângulo em $s_d$:

$$\angle C(s_d) + \angle G(s_d) = -180° \quad\Longrightarrow\quad \angle C(s_d) = -180° - 93{,}81° \equiv +86{,}19°$$

**Atenção para a Pessoa 4:** uma **única** rede de avanço entrega esses 86°. Basta colocar o zero em $-\sigma = -2$, exatamente abaixo de $s_d$: ele contribui 90°, e o polo, bem à esquerda, subtrai pouco. Foi o que a etapa 4 fez:

$$\angle C(s_d) = \underbrace{\angle(s_d+2)}_{+90{,}00°} - \underbrace{\angle(s_d+42{,}94)}_{+3{,}81°} = +86{,}19°$$

> **Cuidado com a fórmula errada.** É tentador usar $\phi_{max} = \arcsin\frac{\alpha-1}{\alpha+1}$ para concluir que uma rede de avanço não passa de ~65°. Essa fórmula dá o **pico da fase sobre o eixo $j\omega$**, na resposta em frequência — com $\alpha = 21{,}5$ ela dá 65,6°, em $\omega = 9{,}27$ rad/s. O projeto por LGR é outra conta: a contribuição angular num **ponto complexo** $s_d$ fora do eixo. Ali o zero sozinho pode passar de 90° se for colocado à esquerda de $\operatorname{Re}(s_d)$ — com o zero em $-0{,}5$, por exemplo, ele contribui 118,8°. O limite de 65° não se aplica aqui.

O custo real de um avanço agressivo não é o ângulo, e sim $\alpha = p/z$: quanto maior, mais a rede amplifica ruído em alta frequência. Aqui $\alpha = 21{,}5$ no modo vértice e 35 no robusto.

Sobre o PI: ele acrescenta fase **negativa** em $s_d$, então aumentaria a necessidade de avanço. Neste projeto ele acabou não sendo usado — a planta é tipo 2 e o erro ao degrau já é nulo sem integrador adicional.

## 3. Como $\tau_m$ e $T_d$ limitam o ganho

A fase da malha aberta é:

$$\angle G(j\omega) = \underbrace{-180°}_{\text{duplo integrador}} \underbrace{- \arctan(\omega\tau_m)}_{\text{motor, até } -90°} \underbrace{- \omega T_d}_{\text{atraso, sem limite}}$$

Três observações:

1. **O duplo integrador já consome os 180°.** A fase *parte* de $-180°$ e só decresce. Não existe nenhuma frequência onde a fase esteja acima de $-180°$, logo não há margem de fase positiva para ganho nenhum — por isso o script reporta que o ganho utilizável com controle proporcional é **nulo**, e não um $K_{max}$ finito.

2. **O polo do motor tira até 90°.** Em $\omega = 1/\tau_m = 13{,}89$ rad/s ele já tirou 45°.

3. **O atraso tira fase sem limite.** $-\omega T_d$ cresce linearmente e **não satura**. Com $T_d = 5$ ms, é $-0{,}29°$ por rad/s — pequeno na banda de interesse (~3 rad/s), mas dominante acima de ~100 rad/s.

O efeito prático: **aumentar o ganho empurra a frequência de cruzamento para cima, justamente onde há menos fase disponível.** Depois que o M4 acrescentar o avanço de fase e a malha ficar estável, é esse mecanismo que estabelece o $K_{max}$ que o M5 vai calcular. Em outras palavras, $\tau_m$ e $T_d$ não limitam o ganho da planta crua (que é inutilizável em qualquer ganho) — eles limitam o ganho da **malha já compensada**.

## 4. Figuras geradas

| Figura | Conteúdo |
|---|---|
| 1 | LGR da planta não compensada |
| 2 | LGR com a região de projeto sombreada, `sgrid(zeta, wn)`, a reta $\operatorname{Re}(s)=-\sigma$ e o alvo $s_d$ |
| 3 | Fase da malha aberta (nunca acima de $-180°$) e amortecimento obtido com $C=K$ contra o exigido |

## 5. Dependência: qual planta usar

O `main.m` traz `G = Gz_lin; % ou Gz_apx`. **Essa escolha afeta diretamente este módulo.**

Pelo `module-2/linearizacao.md`, a `Gz_lin` é um duplo integrador **puro** ($\approx 15{,}873/s^2$): a linearização usa a força como entrada e a posição real como saída, então não contém o polo do motor nem o atraso do sensor. Se o grupo escolher `G = Gz_lin`:

- o LGR fica exatamente sobre o eixo imaginário (marginalmente estável, não instável);
- a análise do item 3 deste documento **fica sem efeito** — não há $\tau_m$ nem $T_d$ para limitar coisa alguma;
- o enunciado pede explicitamente a análise da defasagem do atuador e do atraso do sensor.

**Decisão do grupo: `G = Gz_apx`.** É o que o `main.m` usa, tanto na etapa 3 quanto no projeto do compensador da etapa 4. A `Gz_lin` continua sendo calculada e entra na etapa 5 como segunda previsão linear, com o atraso reintroduzido por Padé.

A linearização confirmou numericamente a razão da escolha: `Gz_lin = 15.873/s²`, com ganho `lim s²·G = 15,8730` igual a `1/m`, dois polos na origem e nenhum zero — duplo integrador puro.

O script trata os dois casos de qualquer forma: detecta o duplo integrador puro e emite `etapa3_planta:PlantaIdeal` avisando que a análise de limite de ganho fica sem efeito.

## 6. Limitações

- A conversão $M_p \to \zeta$ e $t_s \to \sigma$ vale para um **par de polos dominantes de segunda ordem**. A malha fechada final terá ordem maior (planta de ordem 5 mais o compensador), então a região é um guia de projeto, não uma garantia. As métricas reais devem ser medidas pelo M5 com `stepinfo`.
- Zeros de malha fechada próximos aos polos dominantes aumentam o sobressinal além do previsto pelo $\zeta$. Como o compensador do M4 vai acrescentar zeros, é esperado que o $M_p$ medido fique acima da previsão — vale projetar com folga em $\zeta$.
- Os zeros de fase não-mínima em $+600 \pm 346j$ são **artefato da aproximação de Padé**, não do drone. Eles afetam o LGR em alta frequência e limitam a banda alcançável, o que é a representação correta do atraso.
- A análise supõe realimentação unitária e um único laço (altitude), sem acoplamento com os outros eixos.

## 7. Perguntas orais que devo dominar

| Pergunta | Resposta curta |
|---|---|
| Como $M_p$ vira $\zeta$? | $M_p = e^{-\zeta\pi/\sqrt{1-\zeta^2}}$, invertida; só depende de $\zeta$. Vira um cone de 53,76° no plano $s$. |
| Como $t_s$ vira $\sigma$? | A envoltória decai como $e^{-\sigma t}$; critério de 2% dá $t_s = 4/\sigma$, logo $\sigma \ge 2$. Vira o semiplano $\operatorname{Re}(s)\le-2$. |
| Por que o duplo integrador não aceita controle P? | Os dois polos na origem põem o LGR sobre o eixo imaginário: $\zeta=0$ para todo $K$. O ganho percorre o lugar geométrico, não o desloca. |
| Por que atraso e polo do motor reduzem o ganho máximo? | Ambos só subtraem fase ($-\arctan(\omega\tau_m)$ e $-\omega T_d$). Mais ganho ⇒ cruzamento em frequência mais alta ⇒ menos fase ⇒ margem de fase se esgota. |
| Por que os zeros estão no semiplano direito? | São da aproximação de Padé do atraso — um atraso puro tem fase decrescente com magnitude unitária, e Padé reproduz isso com zeros de fase não-mínima. |

## Como rodar

Requisitos: MATLAB com Control System Toolbox. **Não precisa de Simulink** — este módulo roda isolado.

```matlab
addpath('src/module-3');

% com a planta definitiva do grupo:
[zeta, sigma] = etapa3_planta(G);

% sem argumento, usa a planta provisória do PDF:
[zeta, sigma] = etapa3_planta();
```
