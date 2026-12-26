# Engine Sim: som mais realista

Modificação do sintetizador de áudio do Engine Sim (base: `ange-yaghi/engine-sim`, commit `85f7c3b`).
Os scripts `.mr` existentes continuam funcionando. Os parâmetros novos são opcionais.

## O que mudou

| Problema no original | O que foi feito |
|---|---|
| Som abafado: filtro fixo em 1,9 kHz no sinal da física | O corte agora acompanha a frequência da simulação (até 5,5 kHz). Há também um zero exato na metade da frequência da simulação, para não vazar apito numérico. |
| Sem "rasp" (a aspereza, o "rouco" do escape) | Ruído de turbulência do gás saindo pelas válvulas de escape, entre 1 e 6 kHz. Ele sai em rajadas presas a cada pulso do escape, então soma aspereza sem cobrir o tom do motor. A força vem da pressão do jato e o tom vem da velocidade do gás. O nível é calculado em relação ao próprio pulso do escape, então fica consistente entre motores pequenos e grandes. Some em marcha lenta e no alívio, e cresce com carga e rotação. |
| Faltam camadas | **Estouros (afterfire):** ao aliviar em alta rotação com o escape quente. **Admissão e mecânica (opcionais, desligadas por padrão):** pulsos e chiado do ar na admissão; ruído do bloco e estalo das válvulas. Nos testes de audição elas deixaram o som esquisito, por isso vêm em 0. Dá para ligar pelo script ou pelas teclas J e L. |
| Tudo com o mesmo volume e "bombeando": o AGC original reajustava o ganho a cada 23 ms | Cada camada tem um compressor próprio, mais um compressor mestre suave. A plena carga fica um pouco mais alta que a marcha lenta. Quando nada queima (alívio em alta, corte do limitador de giro), o escape real cai cerca de 20 dB: o compressor do escape preenche esse buraco rápido, então o som não some na alta. |
| Clipping duro: 2 a 3,5% das amostras cortadas | Limitador com look-ahead mais saturação suave: 0% de clipping nos 8 motores testados. |
| Som "digital" | O `rand()` no thread de áudio foi trocado por um gerador próprio, rápido e sem travas. |
| O escape não tinha "corpo": o som saía direto do cilindro para o microfone | **Tubo de escape:** o pulso vai e volta dentro do tubo (do coletor até a ponteira), e o tubo "canta" nas próprias ressonâncias. O tom acompanha a temperatura do gás: sobe quando o escape esquenta e desce devagar quando esfria. |
| Todos os cilindros iam direto para o mesmo tubo | **Coletor por cilindro:** cada cano do coletor é simulado com o próprio eco. No coletor, parte do pulso segue para o escape, parte entra nos canos dos outros cilindros e parte volta até a válvula. Canos de comprimentos diferentes dão a cada motor um timbre próprio. Os atrasos usam a velocidade do som do gás quente, não mais a do ar frio (343 m/s). |
| Toda explosão era igual à anterior (só a força variava, e só em baixa) | **Variação de combustão:** a chama de cada ciclo nasce um pouco mais rápida ou mais lenta, o que muda o momento e a força da explosão. É forte em marcha lenta e pequena em alta, e explosões lentas tendem a ser mais fracas. Cada cilindro também tem uma pequena diferença própria de mistura, como num motor de verdade. |
| Estouros com som de "estalo" e mais frequentes em motores com muitos cilindros | Estouros mais encorpados (6 a 20 ms), com a mesma frequência por segundo em qualquer número de cilindros. |
| Convolução (o "abafador", `impulse_response`) pesada: ~10 mil multiplicações por amostra | Convolução por FFT, sem atraso e com o mesmo resultado: 32× mais rápida. |
| Corte de giro "seco": a ignição apagava por um tempo fixo (`limiter_duration`) e o giro despencava | **Corte de giro de carro normal (padrão):** acima do limite corta o combustível de todos os cilindros de uma vez e volta assim que o giro cai ~1,5%. O motor "quica" rápido no limite ("bububu"), sem estouros. O `limiter_duration` virou só o tempo máximo de corte. Como numa central eletrônica, o giro usado é a média da última volta do virabrequim, porque dentro de cada volta ele oscila até ~10% nos motores de poucos cilindros. **Corte de corrida (opcional, `soft_cut` > 0):** um pouco antes do limite pula faíscas aleatórias, cada vez mais à medida que o giro sobe, até cortar todas no limite ("brap-brap"). A mistura que não queimou vai para o escape quente e pode explodir, conforme o `afterfire`. |
| Partida muda: só se ouvia o escape | **Som do motor de arranque (desligado por padrão; no renderizador, `ES_STARTER=1` liga):** clique do solenoide ao virar a chave e ao soltar, zumbido da engrenagem (o tom acompanha o giro do virabrequim e cai a cada compressão: o "rur-rur-rur"), zumbido e escovas do motor elétrico, que trabalha mais forte nas compressões. Tudo passa pela carcaça e pelo bloco, que abafam o que fica acima de uns 2 kHz: um motor girado rápido pelo arranque (os quadriciclos giram a 1200 rpm) não vira apito. Depois que o motor pega, as engrenagens só acompanham e quase não fazem barulho. |
| `noise: 1.0` multiplicava o som do escape por um ruído aleatório (chiado sem relação com a física) | **Ruído do jato de escape:** o `noise` agora controla o ronco do gás saindo pela ponteira. Ele acompanha a velocidade do gás medida na simulação: praticamente zero em marcha lenta (~3 m/s) e forte em carga alta e giro alto (100+ m/s). O tom depende da velocidade e do diâmetro do tubo. |
| `jitter` embaralhava o sinal o tempo todo: um chiado constante por cima da marcha lenta | O `jitter` agora acompanha a velocidade do gás na ponteira: 20% do valor do script na marcha lenta e 100% a partir de 60 m/s. Marcha lenta limpa, aspereza completa em carga. Na Harley, o chiado agudo da marcha lenta caiu ~10 dB e ficou no nível do simulador novo do Ange. |
| Marcha lenta "oca", cheia de médios: as impulse responses são gravações de escapes reais, com os graves cortados e um "calombo" entre 150 e 400 Hz, que somava com as ressonâncias do tubo (agora simuladas) | Ao carregar o motor, o tom geral da impulse response é aplainado entre 40 Hz e 1,5 kHz: corta os calombos (até 12 dB) e devolve os graves (até 15 dB). Acima de 200 Hz quase não levanta vales (no máximo 3 dB), para um escape abafado continuar abafado. Os ecos, a textura e o decaimento continuam os mesmos. Na Harley comparada com o simulador novo do Ange, a diferença nos médios caiu de 7,5 para 4,9 dB na marcha lenta e de 3,7 para 3,0 dB acelerando. |
| Na física, os canos do escape eram "caixas": o gás entrava e saía, mas a onda de pressão não corria por eles. O som do cano era imitado depois, só no áudio | **Canos de escape de verdade (opcional, `exhaust_pipes: 1.0`):** cada cano do coletor e o tubo do escape são simulados em 1D, em pedaços de ~3 cm. O pulso de cada explosão corre pelo cano, bate no coletor e na ponteira, volta como onda de sucção e age no motor: puxa o gás queimado em algumas rotações e empurra de volta em outras (a "sintonia" do escape, que dá picos e vales na curva de força). O som é o gás saindo pela ponteira. Veja a seção abaixo. |
| Motor parado ou travado gerando chiado | Os compressores só se calibram enquanto o motor gira (acima de ~75 rpm). Motor parado = silêncio. A partida (só o motor de arranque) também não entra na calibração, então não sai no volume máximo. |

Bugs corrigidos no caminho:
- `lastValveLift[8]` estourava em motores com mais de 8 cilindros.
- Filtros de atraso do escape estavam fixos em 10 kHz.
- O filtro de ruído usava sempre o canal 0.
- Vazamento de memória no `JitterFilter`.
- Crash no `ConvolutionFilter` sem impulse response.
- Erro de digitação em `ring_buffer.h`.

## Canos de escape de verdade (`exhaust_pipes`)

Liga no nó `engine` com `exhaust_pipes: 1.0` (padrão 0: as caixas do original). No renderizador offline, `ES_PIPES=1` liga e `ES_PIPES=0` desliga, passando por cima do script.

Cano reto fica soando sozinho mesmo sem explosão: a marcha lenta e a desaceleração saem quase tão altas quanto o acelerador aberto. Para um escape com silenciador, use `silencer` no `exhaust_system`: é quanto, em dB, a lã do silenciador tira do som que atravessa o cano final (0 = cano reto, ~10 = escape original de quadriciclo). Só freia a pulsação, não o fluxo do gás.

O que acontece com ele ligado:

- **Caminho do gás:** cilindro → válvula → porta do escape (o `exhaust_runner_volume`, no mínimo 5 cm de duto) → cano do coletor → junção → tubo do escape → ar. A onda corre nos canos; a porta e a junção continuam pequenas caixas.
- **Medidas usadas:** cano do coletor = `primary_tube_length` + `primary_length` do cilindro, com a área do `exhaust_runner_cross_section_area`. Tubo do escape = `length` do `exhaust_system`, com a área do `collector_cross_section_area`. O `primary_flow_rate` e o `outlet_flow_rate` não são usados (quem restringe agora é o próprio cano).
- **Perdas de verdade:** atrito na parede, calor perdido para a parede (a parede tem temperatura própria, que esquenta e esfria devagar), perdas da onda na camada de gás junto da parede, e a ponteira irradia som: notas graves voltam quase inteiras para dentro do cano, agudas saem mais. Testado contra as contas de livro: tubo de choque, frequência de ressonância do tubo (exata, com a correção de ponta de 0,6 raio), vazão de bocal e conservação de massa e energia.
- **Estouros (afterfire):** viram calor solto no gás dos primeiros 12 cm do cano do coletor, numa queima rápida (1,5 a 5 ms, mesma energia). O cano dá o corpo do estouro.
- **Os canos andam juntos:** a física dos canos precisa de passos maiores que os do resto do motor, então ela é calculada a cada 2 ou 3 passos. Todos os canos fazem isso no mesmo passo. Antes, cada cano tinha o seu ritmo, e o descompasso entre o cano do coletor e o tubo do escape fazia a junção "cantar": um apito fino (1 a 2 kHz) na partida e na lenta, que subia conforme o gás esquentava.
- **O que o som do escape deixa de usar:** o eco simulado só no áudio (coletor e tubo, tecla P / `exhaust_resonance`), porque agora quem faz isso é a física. O rasp, o ruído do jato, o `jitter` e a impulse response continuam.

O que muda no motor (exemplo: TRX250EX `a01`, com o cano do coletor de 1,5 m do script; média de 3 s com o dinamômetro segurando o rpm, a leitura varia uns ±3 N·m de um segundo para outro):

| rpm | 2000 | 3000 | 4000 | 5000 | 6000 | 7000 | 8000 |
|---|---|---|---|---|---|---|---|
| Torque com caixas (N·m) | 11,7 | 15,1 | 18,1 | 22,7 | 26,9 | 27,9 | 30,7 |
| Torque com canos (N·m) | 13,1 | 6,3 | 20,3 | 19,7 | 22,2 | 24,8 | 21,4 |

Em 3000 rpm a onda refletida chega na porta com as duas válvulas abertas e empurra gás quente de volta para a admissão (um "buraco" de sintonia, comum em canos longos). Em 2000 e 4000 a onda de sucção chega na hora certa e ajuda. A potência máxima ficou mais perto de um 250 cc real (cerca de 18 kW em vez de 26 kW): o modelo de caixas enchia o cilindro com mistura fria demais (260 K; com os canos, 376 K, mais perto do real).

Cuidados:

- **Os scripts atuais foram ajustados com as caixas.** Com os canos, a força e a marcha lenta mudam (ex.: o `a09` passou a ficar em lenta a 2400 rpm em vez de 1360). Ajuste a borboleta de lenta e as medidas dos canos de novo.
- **Dê medidas reais aos canos.** Se o script não diz o `collector_cross_section_area`, o padrão é um tubo de 4" (10 cm): grande demais para um quadriciclo. Num tubo largo, a junção funciona quase como uma ponta aberta para o cano do coletor.
- **Custo:** o 250 cc roda 2× mais rápido que o tempo real; o V8 com escapes de 4,6 e 5,8 m leva 1,5 s para cada segundo (com caixas: 0,6 s). Para gravar loops tudo bem; para jogar ao vivo com V8 pode ficar pesado.

## Scripts que terminam com `run(...)`

Os scripts do formato mais novo terminam com `run(engine: ..., transmission: ..., vehicle: ...)`. O nó `run` foi adicionado em `es/actions/actions.mr`, então esses scripts carregam direto neste build (no commit original ele não existia).

## Parâmetros novos no script (nó `engine`)

```
engine engine(
    name: "Meu V8",
    // ... seus parâmetros de sempre ...
    exhaust_rasp: 1.0,       // aspereza do escape (0 = desliga, 2 = dobro, até 4)
    intake_sound: 0.0,       // som da admissão (padrão: desligado)
    mechanical_sound: 0.0,   // bloco + válvulas (padrão: desligado)
    afterfire: 0.25,         // estouros ao aliviar (0 = nunca, 1 = bastante, até 4)
    exhaust_resonance: 1.0,  // eco do tubo de escape e do coletor (0 = desliga, até 2)
    exhaust_pipes: 0.0       // 1 = canos de escape de verdade na física (veja a seção acima)
)

ignition_module ignition_module(
    // ... timing_curve, rev_limit, limiter_duration de sempre ...
    soft_cut: 0.0            // 0 = corte de carro normal; 0.04 = corte de corrida nos últimos 4% antes do rev_limit
)
```

O `hf_gain` e o `jitter` continuam funcionando como antes. O `noise` mudou de função: agora é a força do ronco do jato de escape (0 = desliga, 1 = padrão).

## Teclas novas no jogo (segure e gire o scroll; Espaço = ajuste fino)

| Tecla | Ajusta |
|---|---|
| K | Rasp (aspereza do escape) |
| J | Som da admissão |
| L | Som mecânico |
| O | Afterfire (estouros) |
| P | Ressonância do tubo de escape e do coletor |

## Dicas para os seus motores

- **Motores muito agudos/chiados** (nos testes: t01, t02, t04, t05, t08, t09, t10 e t12): use `exhaust_rasp: 0.5`. Eles já eram agudos no original, e o rasp soma mais agudo.
- **`noise`** (todos os seus motores usam 1.0): agora é o ronco do jato de escape em carga alta. Na marcha lenta ele não faz quase nada. Valores menores que 1 também trazem de volta parte do som "cru" da pressão (mais grave), como no original.
- **Corte de giro:** por padrão (`soft_cut: 0`) é o de carro normal: corta o combustível, quica rápido no limite e não estoura. Para um motor preparado ou de corrida, use `soft_cut: 0.04` (corte de faísca aleatório nos últimos 4% antes do `rev_limit`). Nesse modo, os estouros no limitador seguem o `afterfire`: 0 nunca estoura, 0.25 (padrão) de vez em quando, 0.6 soa como preparado e 1 ou mais fica no estilo anti-lag. Em ponto morto, motores 4 cilindros leves "quicam" mais, porque cada explosão sobe uns 200 rpm de uma vez.
- **Tom do rasp:** depende do diâmetro do runner de escape (`exhaust_runner_cross_section_area` no cylinder head) e da velocidade do gás. Runner menor ou rotação maior deixa o rasp mais agudo.
- **`jitter`:** agora pesa só em carga (na marcha lenta fica com 20%). Valores altos (0.5 a 0.7, como nos seus motores) deixam o som acelerado mais áspero.
- **Impulse response = abafador.** O tom geral dela é aplainado automaticamente (veja a tabela), mas o caráter continua: `mild_exhaust_0` abafa bastante o rasp. `minimal_muffling_01`, `minimal_muffling_03` e `sharp_0` deixam o som bem mais aberto.
- **Afterfire:** 0 para carro de rua original, 0,5 a 1 para preparado ou de corrida. Ele controla os estouros ao aliviar e, com `soft_cut` > 0, também no limitador de giro (neste, a subida é bem mais forte: 0.25 quase não estoura, 1 parece anti-lag).
- **Tubo de escape e coletor:** `exhaust_resonance` 0 desliga os ecos (som mais "seco", como antes), 1 é o padrão e 2 deixa o tubo do escape bem marcado. Acima de 1, os harmônicos do motor começam a "acender e apagar" ao passar pelas ressonâncias do tubo quando o giro sobe ou desce. O eco dos canos do coletor fica no máximo em 1, para não virar apito. O comprimento vem de `primary_tube_length`, do `primary_length` de cada cilindro e do `length` do `exhaust_system`. Canos de comprimentos diferentes deixam o som mais irregular.
- **Marcha lenta mais baixa que a plena carga** é intencional. Para subir o volume geral, use Z + scroll.
- A calibração do volume se ajusta sozinha na primeira acelerada. Por isso, a marcha lenta logo após a partida pode soar mais alta por alguns segundos.

## Como compilar (Windows + Visual Studio)

O zip tem só os arquivos alterados. As dependências (o `delta-studio` tem ~800 MB) vêm do repositório original.

1. Instale CMake, Visual Studio (C++ para desktop), SDL2, SDL2_image, Boost e Flex/Bison (ex.: `win_flex_bison`), todos no PATH.
2. Clone o original com os submódulos:
   ```
   git clone --recurse-submodules https://github.com/ange-yaghi/engine-sim
   cd engine-sim
   git checkout 85f7c3b
   ```
3. Extraia o zip **por cima** da pasta `engine-sim`, substituindo os arquivos. Uma alternativa é aplicar o patch com `git apply mudancas.patch`.
4. Compile:
   ```
   mkdir build
   cd build
   cmake ..
   cmake --build . --config Release
   ```
5. Rode o projeto `engine-sim-app`. Se faltar DLL (SDL2 etc.), copie para a pasta do `.exe`.

> Observação: o núcleo da simulação e o sintetizador foram compilados e testados aqui (Linux/clang, com AddressSanitizer). A interface Windows (DirectX) não pôde ser compilada neste ambiente. As mudanças nela são pequenas (`src/engine_sim_application.cpp`). Se der algum erro de compilação, me mande a mensagem.

## Usando o código da Community Edition?

Se você compila a partir do fork *Community Edition* em vez do repositório original, aplique o `mudancas.patch` (ou copie os arquivos). Se o fork tiver mudado os mesmos arquivos, pode ser preciso juntar algumas partes à mão. Os arquivos centrais são `src/synthesizer.cpp`, `include/synthesizer.h`, `include/audio_dsp.h`, `src/leveling_filter.cpp` e `src/piston_engine_simulator.cpp`.

## Renderizador offline (opcional)

O `tools/offline_render` roda a física e o sintetizador sem a interface e grava um `.wav` com um cenário fixo de 20 s: partida, marcha lenta, aceleradas, pull no dinamômetro e alívio. Serve para comparar versões de um motor sem precisar jogar. Foi testado no Linux/clang. No Windows deve funcionar com o mesmo CMake, mas não foi testado.

```
cmake -S tools/offline_render -B build-offline -DCMAKE_BUILD_TYPE=Release
cmake --build build-offline -j
cd assets
../build-offline/engine-sim-render engines/atg-video-2/07_gm_ls.mr v8.wav full
```

O mesmo build gera também duas ferramentas para jogos, com a mesma saída das do remake do ATV Offroad Fury 4 (`tools/engine_sim_dyno` lá), mas com o som desta versão:

- **`engine-sim-dyno motor.mr [lenta] [passo]`:** dinamômetro sem tela. Mede a marcha lenta e a curva de potência com a borboleta toda aberta.
- **`engine-sim-gravar motor.mr pasta [passo] [rpm_inicial]`:** grava os loops do motor com o dinamômetro segurando cada rpm: `lenta.f32`, `on_RRRR.f32` (borboleta aberta) e `off_RRRR.f32` (borboleta fechada), em float32 mono 44100 Hz. O som sai antes dos compressores e do nivelador automático, num volume fixo, então os loops mantêm a diferença real de volume entre lenta, acelerando e soltando. Sem estouros no escape (um loop repetiria o mesmo estouro a cada 2 s; `ES_AFTERFIRE` liga de volta).

As duas mudam sozinhas para a pasta `assets/` desta árvore, então dá para chamar de qualquer lugar. `ES_PIPES` também vale nelas.

O mesmo build gera o `gas-pipe-test`, que confere o cano 1D contra as contas de livro (tubo de choque, ressonância, perdas na parede e na ponta, vazão e conservação de massa e energia) e termina com código 0 se tudo passar.

Cenários disponíveis: `full`, `idle`, `pull`, `limiter` (acelera em ponto morto até o limitador, segura 4 s e alivia), `on:RPM` e `off:RPM` (o dinamômetro segura o rpm com a borboleta aberta ou fechada, igual aos loops do jogo; ex.: `on:8000`). Para testes A/B, dá para usar variáveis de ambiente: `ES_RASP`, `ES_RESONANCE`, `ES_INTAKE`, `ES_MECH`, `ES_AFTERFIRE`, `ES_COMPRESSION`, `ES_CONVOLUTION`, `ES_STARTER`, `ES_JITTER`, `ES_HFGAIN`, `ES_NOISE`, `ES_PIPES` (1 = canos de verdade, 0 = caixas). `ES_TRACE=arquivo.txt` grava, entre 5 e 5,2 s (ou a partir de `ES_TRACE_FROM` segundos), as pressões do cilindro 1, da porta, da admissão e dos canos a cada passo da simulação, e `ENGINE_SIM_PROBE=1` mostra torque, potência e temperaturas dos canos a cada segundo. Por exemplo, `ES_RASP=0` desliga o rasp e `ES_STARTER=1` liga o som do motor de arranque.

## Arquivos alterados

- **Novos:** `include/gas_pipe.h`, `src/gas_pipe.cpp` (cano 1D), `include/pipe_network.h`, `src/pipe_network.cpp` (liga os canos às caixas), `tools/gas_pipe_test/main.cpp`, `include/audio_dsp.h`, `include/impulse_response_tone.h`, `tools/offline_render/*`, `LEIA-ME.md`
- **Áudio:** `include/synthesizer.h`, `src/synthesizer.cpp` (incluindo a saída sem nivelador para gravar loops), `include/leveling_filter.h`, `src/leveling_filter.cpp`, `src/piston_engine_simulator.cpp`, `include/piston_engine_simulator.h`, `include/delay_filter.h`, `include/convolution_filter.h`, `src/convolution_filter.cpp`, `src/jitter_filter.cpp`, `include/ring_buffer.h`
- **Combustão e ignição:** `include/combustion_chamber.h`, `src/combustion_chamber.cpp`, `include/ignition_module.h`, `src/ignition_module.cpp`, `scripting/include/ignition_module_node.h`
- **Parâmetros:** `include/engine.h`, `src/engine.cpp`, `scripting/include/engine_node.h`, `es/objects/objects.mr`, `es/actions/actions.mr` (nó `run`)
- **Interface:** `src/engine_sim_application.cpp` (teclas K/J/L/O/P e parâmetros do script), `README.md` (tabela de teclas), `CMakeLists.txt`
- **Física do escape:** `include/exhaust_system.h`, `src/exhaust_system.cpp`, `include/gas_system.h`, `src/gas_system.cpp` (troca de gás com os canos)
- **Portabilidade** (sem efeito no Windows): `include/gas_system.h`, `src/connecting_rod.cpp`, `scripting/include/object_reference_node.h`
