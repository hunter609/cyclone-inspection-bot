"""Résume results/raw/*.json : CSV, moyenne ± écart-type, tests de Welch et graphiques A contre B."""
import pandas as pd

from ..common import scenario
from . import figures
from .data import RESULTS, load, summary, welch_tests


def main():
    sc = scenario.load()
    figures.scene(sc)
    figures.maps()
    trials = load('essai_*.json')
    if trials.empty:
        raise SystemExit('Aucun essai dans results/raw')
    trials.to_csv(RESULTS / 'essais.csv', index=False)
    cases = load('cas_*.json')
    if not cases.empty:
        cases.to_csv(RESULTS / 'cas_limites.csv', index=False)

    s = summary(trials)
    s.T.to_csv(RESULTS / 'resume.csv', header=[f'arch_{a}' for a in s.index])
    print(s.T.to_string())
    tests = welch_tests(trials)
    tests.to_csv(RESULTS / 'tests_welch.csv', index=False)
    print(pd.DataFrame(tests).to_string(index=False))

    figures.comparison(trials)
    figures.trajectories_figure(sc)
