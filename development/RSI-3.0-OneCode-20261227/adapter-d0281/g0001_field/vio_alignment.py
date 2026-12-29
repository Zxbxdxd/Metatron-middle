"""Keep the sealed VIO validator. Distinguish startup offset refinement from a live regression."""
import decision as d
from decision import ensure


def raw_rows(path):
    return [(int(a),b) for a,b in (row.split(" ",1) for row in path.read_text().splitlines())]


def startup_exclusions(rows,stat,accepted):
    """Identify only the pre-alignment frames already excluded by d.poses.
    Never substitute times. The fifth accepted arrival is the earliest that
    d.pairing or the native receiver may use to anchor a joint observation.
    """
    if stat.get("issues")!=["nonadvancing_mapped_time"] or len(accepted)<5:
        return None
    replay,original=d.poses(rows,None)
    ensure(stat==replay and original==accepted,"vio_reader_record_changed")
    previous=best=last_stamp=last_wall=last_sent=None
    i=0
    rejected=[]
    for line,(arrival,raw) in enumerate(rows,1):
        stamp,wall,sent=map(int,raw.split()[1:4])
        if stamp==last_stamp:
            continue
        offset=arrival-sent
        prior=best
        best=offset if best is None else min(best,offset)
        mapped=sent+best-(wall-stamp)
        if previous is not None and mapped<=previous:
            # A refinement must account for the entire inversion. Do not
            # forgive source regressions, wall-clock jumps or a later gap.
            if (i>=5 or best>=prior or stamp<=last_stamp or wall<=last_wall or sent<=last_sent
                or sent+prior-(wall-stamp)<=previous or arrival-mapped>=d.POSE_LIMIT):
                return None
            rejected.append(dict(line=line,accepted_before=i,offset_improvement_ns=prior-best,
                                 mapped_delta_ns=mapped-previous,source_step_ns=stamp-last_stamp))
        else:
            ensure(i<len(accepted) and accepted[i]==(arrival,mapped),"vio_projection_disagreement")
            previous=mapped
            i+=1
        last_stamp,last_wall,last_sent=stamp,wall,sent
    ensure(i==len(accepted) and rejected,"vio_alignment_accounting")
    # The accepted sequence itself must also meet the transport gap bound.
    if any(b[0]-a[0]>d.GAP or not 0<b[1]-a[1]<=d.GAP for a,b in zip(accepted,accepted[1:])):
        return None
    return dict(raw_issues=stat["issues"],excluded=rejected,first_pairable_ns=accepted[4][0])


def startup_status(path,stat,accepted):
    if stat.get("issues")!=["nonadvancing_mapped_time"]:
        return stat,None
    details=startup_exclusions(raw_rows(path),stat,accepted)
    if not details:
        return stat,None
    return dict(stat,issues=[]),details
