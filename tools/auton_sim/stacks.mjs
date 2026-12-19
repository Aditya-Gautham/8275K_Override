import {dimensions,seatedPinCenter} from './field.mjs';

// User's custom rehearsal setup, not the standard Skills starting inventory.
export function configureGoalStacks(field,settings) {
  const firstId=settings.firstGoalId??'N-S',count=settings.firstGoalStartingPins??0;
  for(const goal of field.goals)goal.comboOrder=goal.id===firstId?'cup-pin':'pin-cup';
  const first=field.goals.find(g=>g.id===firstId);
  if(first&&count>0) {
    field.objects=field.objects.filter(o=>o.initialGoalId!==firstId);
    for(let i=0;i<count;++i)field.objects.push({
      id:`SETUP-${firstId}-PIN-${i+1}`,kind:'pin',color:'yellow',
      x:first.x,y:first.y,z:seatedPinCenter(first)+i*dimensions.pinHeight,
      heading:0,tilt:0,initialGoalId:firstId,preScored:true,
      evidence:'user-requested pre-scored starting pin; illustrative stacking pitch',
    });
  }
  field.scoringSetup={firstGoalId:firstId,startingPins:first?count:0,
    firstComboOrder:'cup-pin',otherComboOrder:'pin-cup',
    evidence:'custom user-requested rehearsal setup; not official initial conditions'};
}

export function goalStackLayout(goal,level,objects) {
  // The matchloader supplies its own order, independent of destination.
  const order=objects.some(o=>o.sourceLoaderId)||goal.comboOrder==='cup-pin'?['cup','pin']:['pin','cup'];
  const ordered=objects.slice().sort((a,b)=>order.indexOf(a.kind)-order.indexOf(b.kind));
  // Preserve the existing illustrative nesting/pitch; only the bottom pin's
  // seating follows the modeled chamfer. This is not a contact-fit solver.
  const base=level===0&&ordered[0]?.kind==='cup' ? goal.height+dimensions.cupHeight/2 :
    seatedPinCenter(goal)+level*dimensions.pinHeight;
  return ordered.map((object,index)=>({object,z:base+index*dimensions.comboPitch}));
}
