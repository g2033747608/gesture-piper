"""Optional initial-pose box, independent from the retained table clearance."""
from .timeline import vector


def validate_workspace(settings, allow_floor_only=False):
    mode=settings.get('workspace_mode','bounded')
    if mode=='table_floor_only':
        if (not allow_floor_only or settings.get('workspace_min_m') is not None
                or settings.get('workspace_max_m') is not None):
            raise ValueError('取消初态小范围需要跟随档，且 workspace_min/max_m 必须为 null')
        return None,None
    if mode!='bounded':raise ValueError('未知 workspace_mode')
    lo=vector(settings['workspace_min_m'],3)
    hi=vector(settings['workspace_max_m'],3)
    if any(l>=h for l,h in zip(lo,hi)):raise ValueError('invalid workspace')
    return lo,hi


def minimum_z(settings):
    return settings['table_z_m']+settings['tool_drop_below_flange_m']+settings['table_clearance_m']


def within(point,settings):
    point=vector(point,3)
    if point[2]<minimum_z(settings):return False
    if settings.get('workspace_mode','bounded')=='table_floor_only':return True
    return all(l<=v<=h for l,v,h in zip(settings['workspace_min_m'],point,settings['workspace_max_m']))


def clip_target(point,lo,hi,floor=None):
    result=list(point);reasons=[]
    if lo is not None and hi is not None:
        result=[min(h,max(l,v)) for v,l,h in zip(result,lo,hi)]
        if result!=list(point):reasons.append('workspace_limited')
    if floor is not None and result[2]<floor:
        result[2]=floor;reasons.append('table_clearance_limited')
    return result,reasons


def workspace_status(settings):
    bounded=settings.get('workspace_mode','bounded')=='bounded'
    spans=[round((h-l)*500,3) for l,h in zip(settings['workspace_min_m'],settings['workspace_max_m'])] if bounded else None
    return dict(workspace_mode=settings.get('workspace_mode','bounded'),
                axis_half_span_mm=spans,half_span_mm=max(spans) if spans else None,
                minimum_flange_z_mm=round(minimum_z(settings)*1000,3))


def validate_trial_joints(reference,limits):
    if len(limits)!=6:raise ValueError('需要六个关节自身限位')
    for q,pair in zip(vector(reference,6),limits):
        lo,hi=vector(pair,2)
        if not lo<q<hi:raise ValueError('参考关节必须位于配置的自身限位内')

def validate_trial_workspace(kind,reference,lo,hi):
    if any(not l<c<h for l,c,h in zip(lo,reference,hi)):
        raise ValueError('参考位置必须位于配置的工作区内')

def validate_trial_table(values,kind):
    table,drop,clearance=vector([values['table_z_m'],values['tool_drop_below_flange_m'],
                                values['table_clearance_m']],3)
    if drop<=0 or clearance<0:raise ValueError('工具下伸量必须为正，桌面余量不可为负')
    return table,drop,clearance

