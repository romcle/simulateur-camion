# Simulateur de camion en virage

Simulateur MATLAB du comportement d'un camion porteur de 18 t en virage. On règle l'angle au volant, la vitesse et le sol ; il trace la trajectoire, la vitesse de lacet, les dérives des pneus et la vitesse latérale.

![Interface du simulateur](figures/interface.png)

## Lancer le simulateur

Ouvrir le dossier dans MATLAB, puis :

```matlab
simulateur_camion
```

La fenêtre s'ouvre avec un premier calcul. Modifier les réglages à gauche et cliquer sur « Simuler ». Aucune toolbox n'est nécessaire. Testé avec MATLAB R2025b.

## Modèle

Le modèle bicyclette ramène les deux roues d'un essieu à une seule. Quatre versions sont superposées, chacune avec une hypothèse de moins :

| Modèle | Ce qu'il ajoute |
|---|---|
| Cinématique | Rien ne glisse : c'est la trajectoire demandée au volant |
| Pneu linéaire | Le pneu dérive, avec un effort proportionnel à la dérive |
| Pneu saturé | L'effort est borné par l'adhérence |
| Kiencke-Nielsen | L'adhérence dépend du sol : asphalte sec ou mouillé, pavés mouillés, neige, verglas |

Les équations sont intégrées par la méthode d'Euler avec un pas de 0,01 s. Le calcul s'arrête si une dérive dépasse 30°, ce que l'interface signale comme un tête-à-queue.

## Résultats

Le camion est sous-vireur et stable à toute vitesse. Son gain en lacet est inférieur de 9 % au gain cinématique à 50 km/h, et de 24 % à 90 km/h.

![Trajectoires selon le sol, 90° au volant](figures/trajectoires-sols.png)

Vitesse de lacet à 50 km/h, après 10 s, avec le modèle de Kiencke-Nielsen :

| Sol | 90° au volant | 180° au volant |
|---|---:|---:|
| Demandé (cinématique) | 11,38 °/s | 22,85 °/s |
| Asphalte sec | 11,36 °/s | 22,73 °/s |
| Asphalte mouillé | 11,36 °/s | 22,73 °/s |
| Pavés mouillés | 11,36 °/s | 11,37 °/s |
| Neige | 6,51 °/s | 7,17 °/s |
| Verglas | 1,73 °/s | 1,88 °/s |

Deux cas ne sont pas encore stabilisés à 10 s. En simulant 60 s, on obtient 7,24 °/s sur neige à 90° et 14,57 °/s sur pavés mouillés à 180°.

## Limites

- Les paramètres du camion sont estimés à partir d'ordres de grandeur, sans fiche technique.
- Les coefficients de Kiencke-Nielsen décrivent un pneu bien plus rigide que le pneu linéaire : les deux ne se comparent pas directement.
- Le modèle est plan. Il ignore le roulis et le transfert de charge, alors qu'un camion peut se renverser avant de glisser.

## Contenu

| Chemin | Description |
|---|---|
| `simulateur_camion.m` | Le simulateur et son interface (nommé `robter_sols.m` dans le rapport) |
| `docs/rapport.pdf` | Le rapport complet, 17 pages |
| `rapport/` | Sources LaTeX, compilables avec Tectonic ou pdfLaTeX |
| `figures/` | Images de ce README |

## Auteurs

Romain Clerc et Florian Armata, SeaTech (Université de Toulon), 2e année, parcours SYSMER.
