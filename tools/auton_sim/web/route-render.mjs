import * as THREE from 'three';
import {Line2} from 'three/addons/lines/Line2.js';
import {LineGeometry} from 'three/addons/lines/LineGeometry.js';
import {LineMaterial} from 'three/addons/lines/LineMaterial.js';
import {routeData} from './route-data.mjs';

export function routeOverlay(frames,offset) {
  const root=new THREE.Group(), {points,ends}=routeData(frames,offset);
  const vertices=points.flatMap(([x,y])=>[x,y,.15]);
  function stroke(color,linewidth,order) {
    const line=new Line2(new LineGeometry().setPositions(vertices),
      new LineMaterial({color,linewidth,depthWrite:false,transparent:true,opacity:1}));
    line.renderOrder=order;
    root.add(line);return line;
  }
  if(points.length>1) {
    stroke(0x123c49,5.5,2);
    stroke(0x26c3ca,2.8,3);
    const played=stroke(0xc6ff56,3.3,4);
    root.userData.advance=index=>{played.geometry.instanceCount=ends[index];};
    // Direction comes from actual travel, including reverse drives, not the robot nose.
    let distance=0;
    const arrows=[];
    for(let i=1;i<points.length;i++){
      const [x,y]=points[i], [u,v]=points[i-1];
      distance+=Math.hypot(x-u,y-v);
      if(distance<18)continue;
      distance=0;
      const a=Math.atan2(y-v,x-u);
      for(const [along,across] of [[-1.7,1.05],[-1.7,-1.05],[.6,0]])
        arrows.push(x+along*Math.cos(a)-across*Math.sin(a),y+along*Math.sin(a)+across*Math.cos(a),.23);
    }
    const geo=new THREE.BufferGeometry();
    geo.setAttribute('position',new THREE.Float32BufferAttribute(arrows,3));
    const mesh=new THREE.Mesh(geo,new THREE.MeshBasicMaterial({color:0xf8ffff,side:THREE.DoubleSide,transparent:true}));
    mesh.renderOrder=5;root.add(mesh);
  }
  for(const [point,color] of [[points[0],0xffffff],[points.at(-1),0xffbb52]]) {
    const ring=new THREE.Mesh(new THREE.RingGeometry(1.15,1.85,40),
      new THREE.MeshBasicMaterial({color,side:THREE.DoubleSide,transparent:true}));
    ring.position.set(...point,.24);ring.renderOrder=6;root.add(ring);
  }
  return root;
}
