"""Ranking for already validated Factory Mesh Flow transfers only."""
from .v74_exterior import exterior_rank


def candidate_key(candidate, bounds, clearance):
    # Upper and lateral exterior corridors are equally preferred.
    # A checked low fallback remains available if no exterior candidate exists.
    return (exterior_rank(candidate.points, bounds, clearance) == 2, candidate.length_mm)
