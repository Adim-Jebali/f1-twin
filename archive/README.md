# Archive : essais abandonnés ou rejetés (gardés pour la traçabilité, voir ../docs/JOURNAL.md)

- `carla/` : passerelle et piste OpenDRIVE de la première version sous CARLA, remplacée par Unity.
- `sac/` : apprentissage par renforcement SAC initialisé par le clone du MPC. Stable, mais sans gain (82,2-82,7 s contre 82,2 s pour le MPC de l'époque).
- `reglages_rejetes/` :
  - enveloppe d'adhérence (mu 3,13, ClA 2,03) : erreur moyenne de Vmin dégradée, de 8,7 à 10,2 ;
  - aileron −15 % : +2,4 s en OCP ;
  - anciennes trajectoires legacy (78,18 s), remplacées par speedfit96.
- `unity/` : voitures adverses (Opponents.cs), retirées : le projet n'a qu'une voiture.
