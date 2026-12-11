// Synthetic MediaPipe results with anatomically shaped hands, ported from
// gesture-system tests/task3/gesture_hand_fixture.mjs. `ratios` moves the thumb
// tip away from the index knuckle: 0 tucks it (rock / closed patterns), 1.2
// spreads it (ILoveYou / palm). FIST with a spread thumb classifies as "like";
// pass tuckThumb to place the tip on the index PIP joint for a real fist.
export function gestureResult(shapes=['PALM'],{ratios,roll=0,dx=0,dy=0,gestures=null,scores,tuckThumb=false,labels}={}) {
  ratios??=shapes.map(()=>1.2);scores??=shapes.map(()=>.95);
  const landmarks=shapes.map((shape,i)=>{
    const cx=(i?.72:.28)+(Array.isArray(dx)?dx[i]:dx),cy=.6+(Array.isArray(dy)?dy[i]:dy);
    const ps=Array.from({length:21},()=>({x:cx,y:cy,z:0}));
    ps[0]={x:cx,y:cy+.07,z:0};
    const chain=(indices,x,extended)=>{
      const pts=extended?[[x,cy],[x,cy-.045],[x,cy-.09],[x,cy-.135]]:[[x,cy],[x,cy-.035],[x+.025,cy-.015],[x+.005,cy+.008]];
      indices.forEach((id,k)=>ps[id]={x:pts[k][0],y:pts[k][1],z:0});
    };
    const flex=shape==='FIST',ily=shape==='ILY';
    chain([5,6,7,8],cx-.045,!flex);
    chain([9,10,11,12],cx-.015,!flex&&!ily);
    chain([13,14,15,16],cx+.02,!flex&&!ily);
    chain([17,18,19,20],cx+.055,!flex);
    const tip={x:cx-.045-ratios[i]*.10,y:cy-.135,z:0};
    const base={x:cx-.03,y:cy+.025,z:0};
    [1,2,3,4].forEach((id,k)=>ps[id]={x:base.x+(tip.x-base.x)*k/3,y:base.y+(tip.y-base.y)*k/3,z:0});
    if(flex&&tuckThumb)ps[4]={...ps[6]};
    return ps.map(p=>{const x=(p.x-cx)*640,y=(p.y-cy)*480;return{x:cx+(x*Math.cos(roll)-y*Math.sin(roll))/640,y:cy+(x*Math.sin(roll)+y*Math.cos(roll))/480,z:p.z};});
  });
  const names=gestures??shapes.map(s=>s==='ILY'?'ILoveYou':s==='FIST'?'Closed_Fist':s==='PALM'?'Open_Palm':'None');
  const hands=labels??shapes.map((_,i)=>i?'Right':'Left');
  return {landmarks,worldLandmarks:landmarks.map(ps=>ps.map(p=>({x:(p.x-.5)*.2,y:(p.y-.5)*.15,z:0}))),
    handedness:hands.map(categoryName=>[{categoryName,score:.99}]),
    gestures:names.map((g,i)=>[{categoryName:g,score:scores[i]}])};
}

// Pose name -> fixture arguments. These are the shapes the control path uses.
export const POSES=Object.freeze({
  palm:[['PALM'],{}],
  ILoveYou:[['ILY'],{}],
  rock:[['ILY'],{ratios:[0]}],
  fist:[['FIST'],{tuckThumb:true}],
  like:[['FIST'],{}],
});
export function poseResult(pose,options={}) {
  const [shapes,base]=POSES[pose];
  return gestureResult(shapes,{...base,...options});
}
