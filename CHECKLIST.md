# Checklist

O que já foi feito e o que falta para o som (e o motor) ficarem mais perto
do real. Detalhes de cada item feito: [LEIA-ME.md](LEIA-ME.md).

## Feito

- [x] Corte de agudos acompanha a frequência da simulação (antes fixo em 1,9 kHz)
- [x] Rasp: turbulência do gás saindo pelas válvulas de escape
- [x] Compressor por camada + mestre (sem "bombear") e limitador sem clipping
- [x] Gerador de ruído próprio no lugar do `rand()`
- [x] Estouros (afterfire) ao aliviar em alta
- [x] Admissão e som mecânico (opcionais, desligados por padrão)
- [x] Convolução (`impulse_response`) por FFT, 32× mais rápida, sem atraso
- [x] Tubo de escape e canos do coletor com eco (só no som)
- [x] Variação de combustão de ciclo para ciclo
- [x] Corte de giro de carro normal (padrão) e de corrida (`soft_cut`)
- [x] Som do motor de arranque
- [x] `noise` vira ruído do jato na ponteira (velocidade do gás)
- [x] `jitter` só pesa em carga: marcha lenta sem chiado
- [x] Tom das impulse responses aplainado: marcha lenta sem médios demais
- [x] Renderizador offline (`tools/offline_render`), com cenários de rpm fixo iguais aos loops do jogo
- [x] **Canos do escape de verdade** (opcional, `exhaust_pipes: 1.0`): a onda
      corre pelo coletor e pelo escape e age no motor (sintonia de escape,
      puxada e refluxo do gás queimado). O som é o gás saindo pela ponteira.

## A fazer

Na física, a admissão ainda é feita de "caixas": o gás entra e sai, mas a
onda de pressão não corre por ela. O escape já pode usar canos de verdade.

- [ ] **Ajustar os motores para os canos:** dar medidas reais aos canos
      (`collector_cross_section_area`, comprimentos) e refazer a lenta e a
      força no `gerar_motores.py` com `exhaust_pipes: 1.0`.
- [ ] **Canos mais rápidos** para usar com V8 ao vivo (hoje 1,5× o tempo real).
- [ ] **Admissão de verdade:** onda nos dutos de admissão (efeito ram) e
      som da admissão vindo dela.
- [ ] **Motor 2 tempos:** janelas no cilindro, cárter que bombeia a mistura
      e câmara de expansão ("panela"). Hoje TRX250R e Banshee são pares de
      cilindros 4 tempos. Depende dos canos de verdade.
- [ ] **Abafador simulado** no lugar da gravação (impulse response).
- [ ] **Perda de calor do gás nas paredes:** hoje o gás passa de 2000 K
      (no real: 400 a 1000 K), o que muda o tom dos canos.
- [ ] **Turbo e compressor de verdade:** hoje é só combustível mais forte
      (Panther, Fireball, Chimera). Falta o assobio, o tempo para encher e
      a válvula de alívio.

## Motores do jogo

- [ ] YFZ450, TRX450R e Predator 500 morrem quando a borboleta abre de uma
      vez na lenta (no engine-sim original também). Não afeta os loops
      (rpm preso no dinamômetro).
- [ ] TRX250EX, TRX250R, Banshee, YFZ450, DS650 e ZX-6R ficam bem ásperos
      acelerando com o som novo: decidir de ouvido se baixa o
      `exhaust_rasp` / `jitter` deles.
- [ ] Gravar os loops do jogo (lenta, on, off) com esta versão.
