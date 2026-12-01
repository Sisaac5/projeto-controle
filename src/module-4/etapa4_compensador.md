# Etapa 4: Compensador de avanço de fase por lugar das raízes

Arquivo: `etapa4_compensador.m`
Uso: `[C, F] = etapa4_compensador(G, zeta, sigma, modo)`

## Resumo

O compensador leva os polos de malha fechada à região de projeto (Mp ≤ 10%, ts ≤ 2 s, ess ≈ 0) usando um **avanço de fase** posicionado pela condição de ângulo do lugar das raízes, mais um **prefiltro** na referência. Todos os resultados abaixo foram obtidos com a planta `G = Gz_apx` (etapa 1) e foram impressos pelo próprio script.

| Modo | C(s) | Prefiltro F(s) |
|---|---|---|
| `'vertice'` (padrão) | (9,427 s + 18,85)/(s + 42,94) | 2/(s + 2) |
| `'robusto'` | (22,7 s + 45,4)/(s + 70) | 2/(s + 2) |

## Entradas e saídas

| | Descrição |
|---|---|
| `G` | planta de projeto (testado só com `Gz_apx`) |
| `zeta`, `sigma` | amortecimento e abscissa mínimos, vindos da etapa 3 (ζ ≥ 0,5912; σ ≥ 2) |
| `modo` | `'vertice'` ou `'robusto'` (opcional) |
| `C` | compensador no ramo direto |
| `F` | prefiltro da referência |

## Como foi projetado

1. **Polo dominante alvo.** Vem da etapa 3: s_d = −2 + 2,7288j, o vértice da região de projeto.
2. **Fase exigida.** A etapa 3 calculou ∠G(s_d) = +93,81°. Pela condição de ângulo (∠C + ∠G = −180°), o compensador precisa fornecer **+86,19°**. Como esse valor é próximo de 90°, o zero do avanço fica quase na vertical de s_d, ou seja, em −σ = −2, e o polo do avanço fica longe, para subtrair pouca fase.
3. **Polo do avanço.** O balanço de fase em s_d fecha com p = −42,94 (modo `'vertice'`).
4. **Ganho.** K = 1/(|G(s_d)|·|C₀(s_d)|) = 9,4274, que faz |C·G| = 1 em s_d, ou seja, o lugar das raízes passa por s_d com esse ganho.

### Por que existe o prefiltro

Em malha fechada, o zero do avanço (em −2) aparece como zero da função de transferência da referência. Como ele está perto dos polos dominantes, eleva muito o sobressinal. O prefiltro F = 2/(s+2) cancela esse zero.

| | Sem prefiltro | Com prefiltro |
|---|---|---|
| Modo `'vertice'` | Mp = 38,5%, ts = 2,30 s | Mp = 8,88%, ts = 1,914 s |
| Modo `'robusto'` | Mp = 35,8%, ts = 1,19 s | Mp = 0,00%, ts = 1,038 s |

Dois fatos que explicam isso: (a) a planta tem dois integradores, então a integral do erro ao degrau é zero (∫e dt = 0) e a resposta em malha fechada **precisa** passar de 1 em algum instante; (b) o prefiltro rompe essa restrição por não estar dentro da malha de realimentação.

**Consequência:** sem o prefiltro, nenhum dos dois projetos cumpre Mp ≤ 10%.

**Decisão do grupo: usar o prefiltro.** O `main.m` monta a estrutura `r → F → (+) → C → G → y`, com realimentação unitária, e a etapa 5 mede o sobressinal sobre `F·feedback(C·G,1)`.

**Ponto a confirmar com o professor antes da apresentação.** O enunciado pede Mp ≤ 10% para um degrau unitário na referência, sem especificar se a estrutura pode ter um elemento fora da malha. Se ele exigir a malha de realimentação unitária pura, o sobressinal medido passa a ser 35,8% (modo robusto) e o projeto não atende. Nesse caso o caminho é reprojetar com o polo dominante mais amortecido, ou cancelar o zero com um atraso dentro da malha, em vez do prefiltro.

### Por que não há PI

A planta já tem dois integradores (tipo 2), então o erro ao degrau já é zero com a malha estável. O PI só acrescentaria rejeição de perturbação constante na entrada da planta, e em busca numérica grosseira (feita fora do MATLAB) ele só piorou o sobressinal. Por isso o compensador é só avanço.

## Os dois modos

**`'vertice'`:** polo dominante exatamente no vértice da região (ζ = 0,5912, σ = 2). Cumpre as especificações, mas sem margem.

**`'robusto'`:** zero em −σ, polo do avanço em −35σ = −70, e ganho K = 22,70 escolhido sobre o lugar das raízes para ζ ≈ 0,70. O polo dominante fica em −4,04 ± 4,11j, dentro da região, com margem.

### Resultados medidos no MATLAB (com prefiltro)

| Especificação | `'vertice'` | `'robusto'` | Limite |
|---|---|---|---|
| Mp | 8,88% | 0,00% | ≤ 10% |
| ts (2%) | 1,914 s | 1,038 s | ≤ 2 s |
| ess | 0 | 0 | ≈ 0 |

Polos de malha fechada: `'vertice'` em −2 ± 2,73j, −8,12, −44,7 e o par do Padé; `'robusto'` em −4,04 ± 4,11j, −4,20, −71,7 e o par do Padé (−600 ± 346j em ambos).

### Sensibilidade a τm e Td

O τm = 72 ms da etapa 1 vem da literatura (Crazyflie 2.1), e o motor do Simulink é instantâneo (τm = 0). Para testar, o compensador foi aplicado a plantas com outros valores (Kz = 1/0,063, Padé de ordem 2):

| τm (s) | Td (s) | `'vertice'`: Mp / ts | `'robusto'`: Mp / ts |
|---|---|---|---|
| 0 | 0,005 | 6,6% / 2,19 s (**não atende**) | 1,3% / 1,16 s |
| 0,072 | 0,005 | 8,9% / 1,91 s | 0,0% / 1,04 s |
| 0,10 | 0,005 | 11,4% / 1,81 s (**não atende**) | 0,6% / 0,92 s |
| 0,072 | 0,020 | 9,8% / 1,85 s | 0,0% / 0,99 s |

O modo `'vertice'` só cumpre as especificações perto do τm adotado. Para τm = 0, o caso do Simulink, o ts passa de 2 s. O modo `'robusto'` cumpre nos quatro casos. (Os valores do `'vertice'` para massa ±20% foram calculados fora do MATLAB e não estão aqui.)

### Esforço de controle

Força total pedida ao degrau de 1 m, no modelo linear (`Tu = F*feedback(C, G)`, medido no MATLAB para o modo `'robusto'`):

| | Valor |
|---|---|
| Pico | **0,619 N** |
| Mínimo | −0,232 N |
| Peso (hover) | 0,618 N |

O pico equivale a pedir quase o dobro do empuxo de equilíbrio por um instante. Estimativa de folga: com saturação do comando em 10 e 500 e `thrustToMotorCommand` = 1530,7, o empuxo total máximo seria ≈ 1,31 N, ou seja, ≈ +0,69 N acima do hover. **É uma estimativa**, que assume empuxo linear no comando, e foi verificada só no ponto de hover. No modo `'vertice'` o pico é menor (≈ 0,41 N, calculado fora do MATLAB).

## Etapa 5: validação

**1. Chamada e prefiltro.** A função devolve **dois** argumentos. O degrau deve ser medido **com o prefiltro**:

```matlab
[C, F] = etapa4_compensador(G, zeta, sigma, 'robusto');   % ou 'vertice'
T   = F*feedback(C*G, 1);
info = stepinfo(T);            % Mp, ts (2%)
ess  = abs(1 - dcgain(T));
```

Sem o `F`, o sobressinal medido sai ≈ 36% a 39%, e o projeto parece reprovado. Esse resultado sem prefiltro é esperado, não é erro de implementação.

**2. Kmax.** A malha compensada **não é condicionalmente estável**. Varrendo o ganho de 1e-10 a 1e3, existe uma **faixa única e contínua**: a malha já é estável com ganho arbitrariamente pequeno e só perde estabilidade no limite superior. Com `k = 1e-8` os polos que saem da origem estão em `-2,10e-08 ± 3,21e-04j`, ou seja, já no semiplano esquerdo — o zero do avanço em −2 puxa esses ramos para a esquerda logo de saída. Não existe Kmin.

O Kmax é, portanto, só o limite superior. Uma forma de calcular, com varredura:

```matlab
L = C*G;  K0 = C.Numerator{1}(1);          % ganho projetado
mult = logspace(-2, 2, 3000);  est = false(size(mult));
for i = 1:numel(mult)
    est(i) = all(real(pole(feedback(mult(i)*L, 1))) < 0);
end
fprintf('Estavel para K entre %.2f e %.2f (projetado: %.2f)\n', ...
    K0*min(mult(est)), K0*max(mult(est)), K0);
```

Refinar com `allmargin(L)`. Resultados medidos:

| Modo | Kmax (multiplicador) | Margem | Ganho de C projetado → máximo | Faixas estáveis |
|---|---:|---:|---|---:|
| `'robusto'` | 9,60× | 19,6 dB | 22,70 → 217,9 | 1 (contínua) |
| `'vertice'` | 10,37× | 20,3 dB | 9,43 → 97,8 | 1 (contínua) |

O `allmargin` do modo robusto devolve `GainMargin = [9,6007 774148]`. **Só a primeira é física**; a segunda é artefato numérico dos polos de Padé em ~600 rad/s e deve ser descartada.

O cálculo está implementado na etapa 5, que retorna `Kmax` como segunda saída.

**3. Comparação com a simulação não linear.** Informações medidas na etapa 2, úteis para ligar o controlador ao airframe:

| Item | Valor |
|---|---|
| Comando de hover por motor | ±236,5157 (motores 2 e 4 com sinal negativo, por causa de `Motordirections = [1 -1 1 -1]`) |
| Conversão força → comando | 1530,7 comandos por newton, por motor (`Vehicle.Motor.thrustToMotorCommand`) |
| Empuxo total no hover | Σ\|cmd\|/1530,7 = 0,6180 N = m·g (simulação de 100 s, t ≥ 20 s) |
| Saturação do comando | 10 a 500 (`Vehicle.Motor.minLimit`, `maxLimit`) |
| Altitude | z = −X_ned(3) |
| Dinâmica do motor no Simulink | nenhuma (`MotorsToW` só tem ganhos, saturação e raiz quadrada) |

Cuidados:

- A perturbação de "mais empuxo" é `[+1 −1 +1 −1]·Δ`, e não `[1 1 1 1]`.
- A conversão linear força ↔ comando foi confirmada **só no ponto de hover**. Em longe do hover, o empuxo ∝ ω² pode divergir.
- O modelo completo (`parrotMinidroneCompetition`) não pode ser linearizado por causa da câmera e do `Flight Control System`, mas **simula**. Para fechar a malha com este controlador, é preciso substituir o `Flight Control System` pelo compensador e pelo prefiltro (blocos *Transfer Fcn*) e fazer as conversões acima. Esse procedimento ainda não foi testado.

**4. O que a simulação não linear deve mostrar.** Com o motor instantâneo (τm = 0), a previsão linear do modo `'robusto'` é Mp ≈ 1,3% e ts ≈ 1,16 s, e a do modo `'vertice'` é Mp ≈ 6,6% e ts ≈ 2,19 s. Se os comandos chegarem a 500 (ou a 10) durante o degrau, há saturação, e a diferença para a previsão linear deve ser explicada por ela. Se saturar no modo `'robusto'`, uma opção é reduzir o ganho (entre 9,4 e 22,7), trocando robustez por esforço.

## Limitações

- Testado só com `Gz_apx`. Com `Gz_lin` (duplo integrador puro, sem motor nem atraso) o projeto deve ser refeito e verificado.
- O τm = 0,072 s é bibliográfico, e o Td = 5 ms vem da simulação. Nenhum foi medido no drone físico.
- A análise de robustez usa modelos lineares. Saturação, acoplamentos e não linearidades só aparecem na etapa 5.
- A decisão de usar o prefiltro e a escolha do modo ainda dependem do grupo e do professor.

## Como rodar

```matlab
addpath(genpath('src'))
[Gz_apx, Kz, tau_m, Td] = etapa1_modelo();
[zeta, sigma] = etapa3_planta(Gz_apx);
[C, F] = etapa4_compensador(Gz_apx, zeta, sigma, 'robusto');
```

Requer Control System Toolbox. Não depende do Simulink nem do projeto Parrot.

