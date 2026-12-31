"""Diagnostic-only surface eligibility accounting; never expands target masks."""
import numpy as np


def exclusion_summary(mesh, original, pairs, eligible, excluded, up):
    from app.path.adaptive_refinement import exterior_side_candidates
    original=np.unique(np.asarray(original,dtype=int))
    refined=np.unique(np.concatenate([np.asarray(ids,dtype=int) for _,ids in pairs])) if pairs else np.empty(0,int)
    reference=np.union1d(original,refined)
    reference=reference[mesh.area_faces[reference]>1e-12]
    excluded=np.asarray(excluded,dtype=np.intp)
    eligible=np.asarray(eligible,dtype=np.intp)
    mount=np.intersect1d(reference,excluded)
    outside=np.setdiff1d(np.setdiff1d(reference,refined),mount)
    side=np.unique(np.concatenate([exterior_side_candidates(mesh,name,ids,up) for name,ids in pairs])) if pairs else np.empty(0,int)
    refined=np.intersect1d(reference,refined)
    side=np.intersect1d(refined,side)
    side_rejected=np.setdiff1d(np.setdiff1d(refined,side),mount)
    visibility=np.setdiff1d(np.setdiff1d(side,eligible),mount)
    groups={'mounting_excluded':mount,'region_assignment':outside,'side_or_normal_rejected':side_rejected,'visibility_or_regional_alignment':visibility}
    return {k:{'faces':len(v),'area_mm2':float(mesh.area_faces[v].sum())} for k,v in groups.items()}
