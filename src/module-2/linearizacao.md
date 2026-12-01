# Etapa 2: Linearização da altitude do Parrot Mambo

Arquivo: `etapa2_linear.m`
Uso: `Gz_lin = etapa2_linear(Gz_apx);`

## Resumo

A etapa 2 linearizou o modelo não linear do Simulink em torno do voo pairado e obteve a função de transferência `Gz_lin(s)` da altitude. Depois comparou `Gz_lin` com o modelo aproximado `Gz_apx` da etapa 1 (resposta ao degrau e Bode).

Resultado medido: `Gz_lin(s) = 15.873/s^2`, exatamente o esperado de `1/(0.063 s^2)`.

| Grandeza | Valor |
|---|---|
| Ganho equivalente `lim s²·G` | 15,8730 kg⁻¹ (`1/m` = 15,8730) |
| Polos | 0, 0 (duplo integrador) |
| Zeros | nenhum |
| Ganho DC | `Inf` (dois integradores) |
| Sistema linearizado | 3 saídas, 3 entradas, 6 estados |

## O que é linearizar e por que no voo pairado

Linearizar é trocar o modelo não linear por sua aproximação de primeira ordem (a "reta tangente") em torno de um ponto de operação. Vale para pequenas variações em torno desse ponto.

O ponto escolhido é o voo pairado: velocidades, ângulos e taxas de giro nulos, com o empuxo total igual ao peso (m·g = 0,063 · 9,81 = 0,6180 N, ou 0,1545 N por motor). É onde o drone deve operar com o controlador funcionando, então as variações em torno dele são pequenas.

## Entrada, saída e convenções

| | Definição |
|---|---|
| Entrada | variação da força total em z, no eixo do corpo (N). Ponto de linearização na saída do subsistema `Motor Forces and Torques` |
| Saída | variação da posição z no referencial NED (m), elemento (3,3) do sistema linearizado |
| Sinal | a força em z do corpo e o z do NED são ambos negativos para cima, então o ganho `z/Fz` é positivo e igual a 1/m |

A entrada em newtons (e não no comando dos motores) evita a conversão de unidades entre comando e força, e permite comparar o ganho diretamente com o `Kz = 1/m` da etapa 1.

## Como foi feito

1. Abre o modelo `nonlinearAirframe` e usa os pontos de linearização gravados nele (ou os recria por código se não existirem).
2. Linearizou em `t = 0`, onde as condições iniciais do modelo são as de voo pairado.
3. Extrai o elemento (3,3), converte para função de transferência e aplica `minreal`.
4. Verifica o ganho: `lim s²·G` deve ser igual a 1/m, e o código avisa se o sinal estiver errado ou se o ganho divergir mais que 0,1%.
5. Imprime polos, zeros e ganho DC, e gera os gráficos de comparação com `Gz_apx`.

### Por que só o airframe e não o modelo completo

O modelo completo (`parrotMinidroneCompetition`) inclui o controlador de voo e o processamento de imagem da câmera. Ao tentar linearizá-lo, o MATLAB parou com o erro de que a Jacobiana do bloco `PARROT Image Conversion` excede o máximo de 2147483647 elementos em memória. Além disso, o `findop` recusa o modelo completo enquanto a opção *Treat each discrete rate as a separate task* está ligada. Por isso linearizamos apenas o `nonlinearAirframe`, que é a planta. O controlador será o compensador projetado pelo grupo.

## Comparação com `Gz_apx`

Como a entrada entra depois dos motores e a saída é a posição real (antes do sensor), `Gz_lin` não contém o polo do motor nem o atraso do sensor. Espera-se, portanto:

- **Ganho:** o mesmo, 1/m, nas duas.
- **Polo do motor:** só em `Gz_apx` (−1/0,072 ≈ −13,9 rad/s). No Simulink o motor é instantâneo: o bloco `MotorsToW` só tem ganhos, saturação e raiz quadrada, sem nenhum estado de dinâmica.
- **Atraso do sensor:** só em `Gz_apx` (Td = 5 ms, aproximado por Padé de ordem 2).

As diferenças aparecem na resposta ao degrau e no Bode, principalmente em altas frequências (fase). O que os gráficos mostraram:

**Degrau (0 a 0,5 s).** As duas sobem como parábola, confirmando o duplo integrador nas duas. A `Gz_lin` sobe mais rápido: em 0,5 s chega a ~1,98 m contra ~1,46 m da `Gz_apx`. A diferença é inteiramente o polo do motor e o atraso, que existem só no modelo aproximado. Não há diferença de ganho, só de atraso efetivo.

**Bode.** As magnitudes são praticamente coincidentes na faixa de interesse, as duas com inclinação de −40 dB/dec, como esperado de `K/s²`. A diferença está na **fase**: a `Gz_lin` fica travada em −180° em toda a faixa, enquanto a `Gz_apx` começa a cair a partir de ~10 rad/s (polo do motor em 13,89 rad/s) e despenca acima de ~200 rad/s por causa do Padé.

Essa perda de fase da `Gz_apx` é justamente o que limita o ganho utilizável, e é o objeto da etapa 3. Como a `Gz_lin` não a tem, o grupo adotou `Gz_apx` como planta de projeto.

## Verificação complementar do equilíbrio (comando → força)

A linearização usa a força como entrada, então ela não passa pelo caminho comando → empuxo. Para confirmar que o ponto de equilíbrio é coerente com o modelo completo, simulamos o `parrotMinidroneCompetition` por 100 s em voo pairado e registramos os comandos dos quatro motores:

| Medida | Valor |
|---|---|
| Comando médio de cada motor (t ≥ 20 s) | ±236,5157 (os motores 2 e 4 têm sinal negativo por causa do ganho `Motordirections = [1 -1 1 -1]`) |
| Desvio padrão | ≈ 1,3 (ruído) |
| Empuxo total = Σ\|cmd\| / `thrustToMotorCommand` (1530,7) | 0,6180 N |
| Peso m·g | 0,6180 N |

O empuxo calculado coincide com o peso, então o modelo está em equilíbrio e a conversão comando → força é consistente. Essa conversão vai ser útil na etapa 5, na comparação com a simulação não linear.

## Limitações

- O ponto de equilíbrio é o estado em `t = 0`, e não uma busca numérica com `findop`. A suposição é que as condições iniciais do modelo já são o voo pairado.
- A planta linearizada é válida só perto do hover. Longe dele, a saturação dos motores (comandos limitados a 10 a 500), o empuxo proporcional a ω² e os acoplamentos entre eixos fazem o modelo não linear divergir.
- A linearização considera a posição real, sem o sensor. Td e o polo do motor só entram no modelo aproximado.

## Como rodar

Requisitos: MATLAB com Simulink, Control System Toolbox, Simulink Control Design, Aerospace Toolbox e Aerospace Blockset, mais o pacote *Simulink Support Package for Parrot Minidrones*.

O projeto Parrot precisa estar aberto, porque ele cria as variáveis do modelo (`Vehicle`, `Estimator`, `g`):

```matlab
parrotMinidroneCompetitionStart
[Gz_apx, Kz, tau_m, Td] = etapa1_modelo();
Gz_lin = etapa2_linear(Gz_apx);
```

Não salve o modelo do Parrot depois de rodar.
