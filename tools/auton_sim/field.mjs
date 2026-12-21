// Dimensions transcribed from VEX Appendix A v2.1 drawings; model simplifications
// are explicit. Coordinates: field center, X right, Y north, Z up; inches.
export const evidence = {
  manual: 'https://manuals.vex.com/v5/override/v2.1/appendix-a/',
  cad: 'https://link.vex.com/docs/26-27/v5rc/field-cad',
  cadStatus: 'Official link located; download blocked on this workstation. No CAD mesh imported.',
  drawingOrigin: 'Bottom-left inside wall. Subtract 70.205 in from X/Y once.',
  placement: 'Standing combos use a cup below a pin. Only the middle of each wall trio carries a pin. Nesting and horizontal cluster orientations are approximate.',
  geometry: 'Dimension-based reconstruction: rounded-square goals, hollow ribbed cups, two-ended pins, framed loaders and toggle bars. Fine molded details/contact remain approximations.',
  dynamics: 'Mass, friction, restitution, lift rate and grip dynamics are assumed, not measured.',
  skills: 'Same anchors; neutral-goal preloaded pins removed. Loader feed is supplied by the simulator interaction mode, not the base field inventory.',
};
export const dimensions = {
  drawingSpan: 140.41, inside: 140.50, wallHeight: 11.5, wallThickness: 1.27,
  goalBase: 5.61, goalTop: 3.49, goalOpening: 2.37,
  goalBaseRadius: 3.22, goalFootHeight: .39,
  lowGoalHeight: 3.25, raisedGoalHeight: 5.77, centerGoalHeight: 8.77,
  pinHeight: 6.5, pinFlangeDiameter: 3.16, pinEndDiameter: 1.4, pinShoulderDiameter: 2.35,
  cupHeight: 6.48, cupEndDiameter: 3.16, cupWaistDiameter: 2.32,
  cupWall: .09, // ASSUMPTION: wall thickness not dimensioned in drawing.
  // The cup rim supports the underside of the pin's center flange.
  comboPitch: 6.48/2 + .16,
  loaderDepth: 3.74, loaderWidth: 4.02, loaderOpening: 3.39,
  loaderHeight: 14.37, loaderExtendedHeight: 22.97, loaderExitHeight: 3.25,
  toggleLength: 25.99, toggleSectionHeight: 2.03, toggleAxisHeight: 13.20, toggleTopAboveAxis: 1.19,
  autonomousTapeWidth: 2.50,
};
export const perimeters = {
  metal: {inside:140.50,wallHeight:11.50,wallThickness:1.27},
  portable: {inside:140.40,wallHeight:11.54,wallThickness:2.00},
};
// Rotate FIELD fixtures, never C++ route coordinates. Positive is CCW viewed
// from above; headings remain clockwise-positive and therefore subtract angle.
export function rotateFieldPoint(x,y,degrees=0) {
  const a=degrees*Math.PI/180,c=Math.cos(a),s=Math.sin(a);
  return {x:+(x*c-y*s).toFixed(6),y:+(x*s+y*c).toFixed(6)};
}
function orientField(field,degrees) {
  field.rotationDeg=degrees;
  for(const item of [...field.goals,...field.objects,...field.loaders,...field.toggles]) {
    item.drawingX=item.x;item.drawingY=item.y;
    Object.assign(item,rotateFieldPoint(item.x,item.y,degrees));
    item.heading=((item.heading??0)-degrees+360)%360;
  }
  return field;
}
// At the modeled goal opening, the lower pin chamfer expands from radius
// 1.175 at local Z=-.32 to radius 1.58 at Z=-.16. Seat that surface on the rim:
// the narrow end enters the depression, rather than floating above the goal.
export function seatedPinCenter(goal) {
  const supportZ=-.32+(dimensions.goalOpening/2-1.175)/(1.58-1.175)*.16;
  return goal.height-supportZ;
}
export function makeField(preset='match',rotationDeg=0,perimeter='metal') {
  if(![0,90,180,270].includes(rotationDeg))throw Error('Field rotation must be a quarter turn');
  if(!perimeters[perimeter])throw Error('Unknown perimeter');
  const fieldDimensions={...dimensions,...perimeters[perimeter]};
  const c = 70.205;
  const coord = (x,y) => [+(x-c).toFixed(3), +(y-c).toFixed(3)];
  const goalAnchors = [
    ['R-S',46.66,23.11,'red',3.25], ['R-W',23.11,46.66,'red',3.25],
    ['B-N',93.75,117.30,'blue',3.25], ['B-E',117.30,93.75,'blue',3.25],
    ['N-S',93.75,23.11,'neutral',5.77], ['N-E',117.30,46.66,'neutral',5.77],
    ['N-N',46.66,117.30,'neutral',5.77], ['N-W',23.11,93.75,'neutral',5.77],
    ['CENTER',70.205,70.205,'neutral',8.77],
  ];
  const goals = goalAnchors.map(([id,x,y,color,height])=>({id,...Object.fromEntries(['x','y'].map((k,i)=>[k,coord(x,y)[i]])),height,color,
    evidence:'dimensioned', source:'GoalSpecs.png + FieldElementLocations.png'}));
  const objects = [];
  const add = (kind,id,x,y,z,color='yellow',extra={})=>objects.push({id,kind,x,y,z,color,heading:0,tilt:0,
    evidence:'dimensioned anchor; simplified shape', ...extra});
  if(preset==='sandbox') {
    return {dimensions:fieldDimensions,evidence,perimeter,rotationDeg:0,goals:[{...goals[0],id:'SANDBOX',x:0,y:24}],
      objects:[{id:'TEST-PIN',kind:'pin',x:0,y:0,z:3.27,color:'red',heading:0,tilt:0,evidence:'test fixture'}],loaders:[],toggles:[]};
  }
  // SideView.png shows a cup under each upright pin, including the center
  // of each wall trio. Give both pieces permanent identities at field setup.
  const standing=(group,pinId,cupId,[x,y],color)=>{
    const base=dimensions.cupHeight/2+.01;
    add('cup',cupId,x,y,base,'neutral',{comboGroup:group});
    add('pin',pinId,x,y,base+dimensions.comboPitch,color,{comboGroup:group});
  };
  [[23.11,23.11,'yellow'],[46.66,46.66,'yellow'],[93.75,93.75,'yellow'],[117.3,117.3,'yellow'],
   [46.66,70.205,'red'],[70.205,46.66,'red'],[70.205,93.75,'blue'],[93.75,70.205,'blue']]
    .forEach(([x,y,color],i)=>standing(`UPRIGHT-${i+1}`,`PIN-${i+1}`,`CUP-${i+1}`,coord(x,y),color));
  // The two empty side cups are not partners for the center pin.
  [[46.66,1.58,'x'],[93.75,1.58,'x'],[46.66,138.83,'x'],[93.75,138.83,'x'],
   [1.58,46.66,'y'],[1.58,93.75,'y'],[138.83,46.66,'y'],[138.83,93.75,'y']]
    .forEach(([x,y,axis],i)=>{
      const p=coord(x,y);
      standing(`WALL-${i+1}`,`WALL-PIN-${i+1}`,`WALL-CUP-${i+1}-0`,p,'yellow');
      for(const sign of [-1,1]) add('cup',`WALL-CUP-${i+1}-${sign}`,p[0]+(axis==='x'?sign*3.16:0),p[1]+(axis==='y'?sign*3.16:0),3.25,'neutral',
        {besideGroup:`WALL-${i+1}`,evidence:'Empty side cup beside the upright wall combo'});
    });
  // Four cross clusters: published hub coordinates, inferred radial pin bodies.
  [[23.11,117.3],[46.66,93.75],[93.75,46.66],[117.3,23.11]].forEach(([x,y],i)=>{
    const p=coord(x,y);
    add('cup',`CROSS-CUP-${i+1}`,...p,3.25,'neutral',{evidence:'inferred hub cup'});
    for(let j=0;j<4;j++) {
      const a=j*Math.PI/2;
      add('pin',`CROSS-PIN-${i+1}-${j}`,p[0]+5.3*Math.sin(a),p[1]+5.3*Math.cos(a),1.6,
        j%2?'red':'blue',{heading:j*90,tilt:90,evidence:'photo-inferred lying orientation/radial spacing'});
    }
  });
  if(preset==='match') goals.filter(g=>g.color==='neutral').forEach(g=>
    add('pin',`GOAL-PIN-${g.id}`,g.x,g.y,seatedPinCenter(g),'yellow',
      {initialGoalId:g.id,preScored:true,evidence:'neutral-goal preload; seating follows simplified pin/rim geometry'}));
  const loaders=[];
  for(const x of [-68.335,68.335])for(const y of [-58.765,58.765])loaders.push({id:`LOADER-${x<0?'R':'B'}-${y<0?'S':'N'}`,x,y,height:dimensions.loaderHeight,
    heading:x<0?90:270,color:x<0?'red':'blue',evidence:'dimensioned low loader configuration; frame/panels reconstructed from LoaderSpecs.png'});
  const w=fieldDimensions.inside/2+fieldDimensions.wallThickness/2;
  const toggles=[{id:'TOGGLE-S',x:0,y:-w,heading:0,color:'red'},{id:'TOGGLE-N',x:0,y:w,heading:180,color:'blue'},
    {id:'TOGGLE-W',x:-w,y:0,heading:90,color:'red'},{id:'TOGGLE-E',x:w,y:0,heading:270,color:'blue'}]
    .map(t=>({...t,height:dimensions.toggleAxisHeight+dimensions.toggleTopAboveAxis,
      evidence:'25.99 in bar, 13.20 in axle height; rounded triangular section approximated; no toggle actuation physics'}));
  return orientField({dimensions:fieldDimensions,evidence,perimeter,goals,objects,loaders,toggles},rotationDeg);
}
