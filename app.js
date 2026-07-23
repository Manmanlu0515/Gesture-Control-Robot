import * as THREE from 'three';
import URDFLoader from 'https://cdn.jsdelivr.net/npm/urdf-loader@0.13.1/src/URDFLoader.js';

const $=selector=>document.querySelector(selector);
const video=$('#camera'),handCanvas=$('#handCanvas'),robotCanvas=$('#robotCanvas'),tcpTarget=$('#tcpTarget'),handCursor=$('#handCursor');
const gestureLabel=$('#gestureLabel'),confidenceBar=$('#confidenceBar'),trackingLabel=$('#trackingLabel'),trackingDot=$('#trackingDot');
let hands=null,stream=null,processing=false,robotControl=null;
let singleHandMode='open',fistFrames=0,openFrames=0,filteredPointer=null;

const clamp=(value,min,max)=>Math.max(min,Math.min(max,value));
const distance=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
const deadband=(value,size)=>Math.abs(value)<size?0:value-Math.sign(value)*size;

function solveLinear(matrix,vector){
  const n=vector.length,aug=matrix.map((row,index)=>[...row,vector[index]]);
  for(let column=0;column<n;column++){
    let pivot=column;
    for(let row=column+1;row<n;row++)if(Math.abs(aug[row][column])>Math.abs(aug[pivot][column]))pivot=row;
    if(Math.abs(aug[pivot][column])<1e-9)return Array(n).fill(0);
    [aug[column],aug[pivot]]=[aug[pivot],aug[column]];
    const divisor=aug[column][column];for(let cell=column;cell<=n;cell++)aug[column][cell]/=divisor;
    for(let row=0;row<n;row++)if(row!==column){const factor=aug[row][column];for(let cell=column;cell<=n;cell++)aug[row][cell]-=factor*aug[column][cell]}
  }
  return aug.map(row=>row[n]);
}

function quaternionError(target,current){
  const error=target.clone().multiply(current.clone().invert());
  if(error.w<0)error.set(-error.x,-error.y,-error.z,-error.w);
  const angle=2*Math.acos(clamp(error.w,-1,1)),denominator=Math.sqrt(Math.max(1-error.w*error.w,0));
  if(denominator<1e-5||angle<1e-5)return new THREE.Vector3();
  return new THREE.Vector3(error.x/denominator,error.y/denominator,error.z/denominator).multiplyScalar(Math.min(angle,.55));
}

function initRobot(){
  const renderer=new THREE.WebGLRenderer({canvas:robotCanvas,alpha:true,antialias:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.outputColorSpace=THREE.SRGBColorSpace;
  const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(32,1,.1,100);
  camera.position.set(6.6,4.1,8.8);camera.lookAt(0,2.05,0);
  scene.add(new THREE.HemisphereLight(0xffffff,0x162225,2.8));
  const key=new THREE.DirectionalLight(0xffffff,3.4);key.position.set(4,8,6);scene.add(key);
  const rim=new THREE.DirectionalLight(0x69d6e3,2.4);rim.position.set(-5,4,-4);scene.add(rim);
  const root=new THREE.Group();root.position.set(.62,-.45,0);scene.add(root);

  const jointNames=['shoulder_pan_joint','shoulder_lift_joint','elbow_joint','wrist_1_joint','wrist_2_joint','wrist_3_joint'];
  const attachedPose=[.04,-.78,-1.18,-.78,1.57,0];
  const jointState=Object.fromEntries(jointNames.map((name,index)=>[name,{value:attachedPose[index],min:-6.18,max:6.18,maxSpeed:index<3?3.14:6.28}]));
  let robot=null,endLink=null,yawTarget=3.14159,pitchTarget=0,zoomTarget=1,yaw=3.14159,pitch=0,zoom=1;
  let guiding=false,guideSource=null,handAnchor=null,tcpAnchor=new THREE.Vector3(),desiredTarget=new THREE.Vector3(),servoTarget=new THREE.Vector3(),targetVelocity=new THREE.Vector3(),targetOrientation=new THREE.Quaternion(),lastCommandTime=0,settlingUntil=0;
  let orbitDrag=false,mouseGuide=false,lastX=0,lastY=0;

  const manager=new THREE.LoadingManager();
  manager.onLoad=()=>{if(robot){root.add(robot);trackingLabel.textContent=stream?'SHOW YOUR HAND':'CAMERA OFF'}};
  manager.onError=url=>{trackingLabel.textContent='MODEL ERROR';console.error('Asset failed',url)};
  const loader=new URDFLoader(manager);
  loader.load('./assets/models/ur3e/ur3e.urdf',loaded=>{
    robot=loaded;robot.rotation.x=-Math.PI/2;robot.scale.setScalar(6.8);
    jointNames.forEach(name=>robot.setJointValue(name,jointState[name].value));
    endLink=robot.links?.flange||robot.getObjectByName('flange')||robot.links?.wrist_3_link||robot.getObjectByName('wrist_3_link');
  });

  const resize=()=>{const rect=robotCanvas.getBoundingClientRect();renderer.setSize(rect.width,rect.height,false);camera.aspect=rect.width/rect.height;camera.updateProjectionMatrix()};
  new ResizeObserver(resize).observe(robotCanvas);resize();

  const getEndPose=()=>{
    if(!endLink)return null;scene.updateMatrixWorld(true);
    return{position:endLink.getWorldPosition(new THREE.Vector3()),orientation:endLink.getWorldQuaternion(new THREE.Quaternion())};
  };
  const projectPoint=point=>{const projected=point.clone().project(camera);return{x:(projected.x+1)/2,y:(1-projected.y)/2,depth:projected.z}};
  const screenToPlane=(pointer,planePoint)=>{
    const rayPoint=new THREE.Vector3(pointer.x*2-1,1-pointer.y*2,.5).unproject(camera);
    const direction=rayPoint.sub(camera.position).normalize(),normal=camera.getWorldDirection(new THREE.Vector3());
    const denominator=direction.dot(normal);if(Math.abs(denominator)<1e-5)return planePoint.clone();
    const amount=planePoint.clone().sub(camera.position).dot(normal)/denominator;
    return camera.position.clone().addScaledVector(direction,amount);
  };
  const clampTargetToWorkspace=target=>{
    const shoulder=robot?.joints?.shoulder_pan_joint;if(!shoulder)return target;
    scene.updateMatrixWorld(true);const center=shoulder.getWorldPosition(new THREE.Vector3()),scale=robot.getWorldScale(new THREE.Vector3()).x;
    const offset=target.clone().sub(center),reach=.505*scale;
    if(offset.length()>reach)target.copy(center).add(offset.setLength(reach));
    return target;
  };
  const getOverlay=()=>{
    const pose=getEndPose();if(!pose)return{flange:null,target:null,active:guiding};
    return{flange:projectPoint(pose.position),target:guiding?projectPoint(servoTarget):null,active:guiding};
  };
  const beginGuidance=(pointer,depthSignal,now,source,force=false)=>{
    const pose=getEndPose();if(!pose)return false;
    const flange=projectPoint(pose.position),near=Math.hypot(pointer.x-flange.x,pointer.y-flange.y)<.12;
    if(!force&&!near)return false;
    guiding=true;guideSource=source;handAnchor={pointer:{...pointer},depth:Math.max(depthSignal,.001),plane:screenToPlane(pointer,pose.position)};
    tcpAnchor.copy(pose.position);desiredTarget.copy(pose.position);servoTarget.copy(pose.position);targetVelocity.set(0,0,0);targetOrientation.copy(pose.orientation);lastCommandTime=now;
    return true;
  };
  const moveGuidance=(pointer,depthSignal,now)=>{
    if(!guiding||!handAnchor)return;
    const currentPlane=screenToPlane(pointer,tcpAnchor),planeDelta=currentPlane.sub(handAnchor.plane);
    const depthRatio=clamp(depthSignal/handAnchor.depth-1,-.34,.34),forward=camera.getWorldDirection(new THREE.Vector3());
    planeDelta.x=deadband(planeDelta.x,.025);planeDelta.y=deadband(planeDelta.y,.025);planeDelta.z=deadband(planeDelta.z,.025);
    desiredTarget.copy(tcpAnchor).add(planeDelta).addScaledVector(forward,-depthRatio*1.65*zoom);
    clampTargetToWorkspace(desiredTarget);lastCommandTime=now;
    // Advance once on every input sample as well as in the render loop. This keeps
    // quick pinches and short mouse drags responsive without removing damping.
    servoTarget.lerp(desiredTarget, guideSource === 'mouse' ? 0.18 : 0.11);solveIK(1/60);
  };
  const endGuidance=(settle=false)=>{
    guiding=false;guideSource=null;handAnchor=null;settlingUntil=settle?performance.now()+550:0;
    if(!settle){targetVelocity.set(0,0,0);const pose=getEndPose();if(pose){desiredTarget.copy(pose.position);servoTarget.copy(pose.position)}}
  };

  const solveIK=dt=>{
    if(!robot||!endLink)return;
    for(let iteration=0;iteration<2;iteration++){
      scene.updateMatrixWorld(true);
      const endPosition=endLink.getWorldPosition(new THREE.Vector3()),endOrientation=endLink.getWorldQuaternion(new THREE.Quaternion());
      const positionError=servoTarget.clone().sub(endPosition),rotationError=quaternionError(targetOrientation,endOrientation),orientationWeight=.25;
      if(positionError.lengthSq()<1e-6&&rotationError.lengthSq()<1e-6)break;
      const columns=jointNames.map(name=>{
        const joint=robot.joints[name],jointPosition=joint.getWorldPosition(new THREE.Vector3());
        const localAxis=joint.axis?.clone?.()||new THREE.Vector3(0,0,1),axis=localAxis.applyQuaternion(joint.getWorldQuaternion(new THREE.Quaternion())).normalize();
        const linear=axis.clone().cross(endPosition.clone().sub(jointPosition));
        return[linear.x,linear.y,linear.z,axis.x*orientationWeight,axis.y*orientationWeight,axis.z*orientationWeight];
      });
      const error=[positionError.x,positionError.y,positionError.z,rotationError.x*orientationWeight,rotationError.y*orientationWeight,rotationError.z*orientationWeight];
      const damping=.22,matrix=Array.from({length:6},()=>Array(6).fill(0));
      for(let row=0;row<6;row++)for(let column=0;column<6;column++){
        for(let joint=0;joint<6;joint++)matrix[row][column]+=columns[joint][row]*columns[joint][column];
        if(row===column)matrix[row][column]+=damping*damping;
      }
      const solved=solveLinear(matrix,error),delta=columns.map(column=>column.reduce((sum,value,index)=>sum+value*solved[index],0)*.72);
      jointNames.forEach((name,index)=>{
        const state=jointState[name],maxStep=state.maxSpeed*dt*.58/2;
        let step=clamp(delta[index],-maxStep,maxStep),distanceToLimit=Math.min(state.value-state.min,state.max-state.value);
        if(distanceToLimit<.18&&((step<0&&state.value-state.min<.18)||(step>0&&state.max-state.value<.18)))step*=clamp(distanceToLimit/.18,0,1);
        state.value=clamp(state.value+step,state.min,state.max);robot.setJointValue(name,state.value);
      });
    }
  };

  robotControl={
    setOrbit(nextYaw,nextPitch){yawTarget=nextYaw;pitchTarget=clamp(nextPitch,-.48,.55)},
    setZoom(value){zoomTarget=clamp(value,.62,1.65)},
    freezeOrbit(){yawTarget=yaw;pitchTarget=pitch},
    freezeZoom(){zoomTarget=zoom},
    freezeView(){yawTarget=yaw;pitchTarget=pitch;zoomTarget=zoom},
    getOverlay,
    endGuidance:()=>endGuidance(false),
    updateHand(pointer,depthSignal,isFist,justFisted,now){
      const overlay = getOverlay();
      const near=overlay.flange&&Math.hypot(pointer.x-overlay.flange.x,pointer.y-overlay.flange.y)<.12;
      if(justFisted&&!guiding&&near)beginGuidance(pointer,depthSignal,now,'hand');
      if(isFist&&guiding&&guideSource==='hand')moveGuidance(pointer,depthSignal,now);
      else if(!isFist&&guideSource==='hand')endGuidance(true);
      return{...getOverlay(),isFist,near,selected:guiding&&guideSource==='hand'};
    }
  };

  const pointerPosition=event=>{const rect=robotCanvas.getBoundingClientRect();return{x:(event.clientX-rect.left)/rect.width,y:(event.clientY-rect.top)/rect.height}};
  robotCanvas.addEventListener('pointerdown',event=>{
    const pointer=pointerPosition(event);mouseGuide=beginGuidance(pointer,1,performance.now(),'mouse');orbitDrag=!mouseGuide;lastX=event.clientX;lastY=event.clientY;robotCanvas.setPointerCapture(event.pointerId);
  });
  robotCanvas.addEventListener('pointermove',event=>{
    if(mouseGuide){moveGuidance(pointerPosition(event),1,performance.now());return}
    if(!orbitDrag)return;yawTarget+=(event.clientX-lastX)*.009;pitchTarget=clamp(pitchTarget+(event.clientY-lastY)*.006,-.48,.55);lastX=event.clientX;lastY=event.clientY;
  });
  robotCanvas.addEventListener('pointerup',()=>{if(mouseGuide)endGuidance(true);mouseGuide=false;orbitDrag=false});
  robotCanvas.addEventListener('pointercancel',()=>{if(mouseGuide)endGuidance(false);mouseGuide=false;orbitDrag=false});
  robotCanvas.addEventListener('wheel',event=>{event.preventDefault();zoomTarget=clamp(zoomTarget-event.deltaY*.0007,.62,1.65)},{passive:false});

  let lastFrameTime=performance.now();
  function frame(now){
    const dt=Math.min(Math.max((now-lastFrameTime)/1000,0),.033);lastFrameTime=now;
    yaw+=(yawTarget-yaw)*.09;pitch+=(pitchTarget-pitch)*.09;zoom+=(zoomTarget-zoom)*.09;
    root.rotation.y=yaw;root.rotation.x=pitch;root.scale.setScalar(zoom);
    if(guiding&&now-lastCommandTime>180)endGuidance(false);
    if(guiding||now<settlingUntil){
      const acceleration=desiredTarget.clone().sub(servoTarget).multiplyScalar(48).addScaledVector(targetVelocity,-13.8);
      targetVelocity.addScaledVector(acceleration,dt);servoTarget.addScaledVector(targetVelocity,dt);solveIK(dt);
    }else if(settlingUntil){
      settlingUntil=0;targetVelocity.set(0,0,0);const pose=getEndPose();if(pose){desiredTarget.copy(pose.position);servoTarget.copy(pose.position)}
    }
    const tcpPose=getEndPose();
    if(tcpPose){
      const projected=projectPoint(tcpPose.position);
      tcpTarget.style.left=`${projected.x*100}%`;tcpTarget.style.top=`${projected.y*100}%`;
      tcpTarget.classList.toggle('active',guiding);tcpTarget.classList.add('ready');
    }
    renderer.render(scene,camera);requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}

function drawTcpOverlay(context,overlay,pointer){
  if(!overlay?.flange)return;
  const width=handCanvas.width,height=handCanvas.height,flangeX=(1-overlay.flange.x)*width,flangeY=overlay.flange.y*height;
  context.save();context.strokeStyle=overlay.active?'#ffffff':'#c8ff3d';context.fillStyle=overlay.active?'#c8ff3d3a':'#c8ff3d16';context.lineWidth=overlay.active?4:2;if(!overlay.active)context.setLineDash([6,7]);
  context.beginPath();context.arc(flangeX,flangeY,overlay.active?25:18,0,Math.PI*2);context.fill();context.stroke();context.restore();
  if(overlay.target){
    const targetX=(1-overlay.target.x)*width,targetY=overlay.target.y*height;
    context.save();context.strokeStyle='#c8ff3d';context.lineWidth=2;context.setLineDash([5,6]);context.beginPath();context.moveTo(flangeX,flangeY);context.lineTo(targetX,targetY);context.stroke();context.setLineDash([]);
    context.beginPath();context.arc(targetX,targetY,10,0,Math.PI*2);context.stroke();context.restore();
  }
  if(overlay.active&&pointer){context.save();context.strokeStyle='#ffffff88';context.lineWidth=2;context.beginPath();context.moveTo((1-pointer.x)*width,pointer.y*height);context.lineTo(flangeX,flangeY);context.stroke();context.restore()}
}

function handDepthSignal(hand){return(distance(hand[0],hand[9])+distance(hand[5],hand[17])+distance(hand[0],hand[12]))/3}

function getPalmPointer(hand){
  const anchors=[hand[0],hand[5],hand[9],hand[13],hand[17]],center=anchors.reduce((sum,point)=>({x:sum.x+point.x,y:sum.y+point.y}),{x:0,y:0});
  const next={x:1-center.x/anchors.length,y:center.y/anchors.length};
  if(!filteredPointer)filteredPointer={...next};
  filteredPointer.x+=(next.x-filteredPointer.x)*.42;filteredPointer.y+=(next.y-filteredPointer.y)*.42;
  return{...filteredPointer};
}

function classifyHandPose(hand){
  const wrist=hand[0],pairs=[[8,6],[12,10],[16,14],[20,18]];
  const extendedCount=pairs.reduce((count,[tip,pip])=>count+(distance(hand[tip],wrist)>distance(hand[pip],wrist)*1.08?1:0),0);
  const fistCandidate=extendedCount<=1;
  if(fistCandidate){fistFrames=Math.min(fistFrames+1,5);openFrames=0}
  else if(extendedCount>=3){openFrames=Math.min(openFrames+1,5);fistFrames=0}
  const previous=singleHandMode;
  if(singleHandMode==='open'&&fistFrames>=3)singleHandMode='fist';
  else if(singleHandMode==='fist'&&openFrames>=2)singleHandMode='open';
  return{mode:singleHandMode,justFisted:previous!=='fist'&&singleHandMode==='fist',fistCandidate,extendedCount};
}

function resetSingleHandState(){singleHandMode='open';fistFrames=0;openFrames=0;filteredPointer=null;handCursor.className=''}

function updateHandCursor(pointer,interaction,mode){
  handCursor.style.left=`${pointer.x*100}%`;handCursor.style.top=`${pointer.y*100}%`;
  handCursor.className=`visible ${interaction?.near?'near ':''}${mode==='fist'?'fist ':''}${interaction?.selected?'dragging':''}`.trim();
}

function singleHandScale(hand){
  const palmWidth=Math.max(distance(hand[5],hand[17]),.001),fingerSpread=distance(hand[4],hand[8])/palmWidth;
  return THREE.MathUtils.mapLinear(clamp(fingerSpread,.18,1.4),.18,1.4,.74,1.3);
}

function drawTracking(results){
  const context=handCanvas.getContext('2d');handCanvas.width=video.videoWidth||1280;handCanvas.height=video.videoHeight||720;context.clearRect(0,0,handCanvas.width,handCanvas.height);
  const detected=results.multiHandLandmarks||[];
  if(!detected.length){robotControl?.freezeView();robotControl?.endGuidance();resetSingleHandState();drawTcpOverlay(context,robotControl?.getOverlay(),null);gestureLabel.textContent='SHOW ONE HAND';confidenceBar.style.width='12%';trackingLabel.textContent='SEARCHING';return}
  trackingLabel.textContent=`TRACKING ${detected.length} HAND${detected.length>1?'S':''}`;trackingDot.classList.add('live');confidenceBar.style.width='96%';
  context.strokeStyle='#c8ff3d';context.lineWidth=2;detected.forEach(hand=>{[0,4,8,12,16,20].forEach(index=>{const point=hand[index];context.beginPath();context.arc(point.x*handCanvas.width,point.y*handCanvas.height,index===0?5:8,0,Math.PI*2);context.stroke()})});
  if(detected.length>=2){
    robotControl?.endGuidance();robotControl?.freezeZoom();resetSingleHandState();const a=detected[0][9],b=detected[1][9];
    const centerX=(a.x+b.x)/2,centerY=(a.y+b.y)/2;robotControl?.setOrbit((.5-centerX)*Math.PI*2,(centerY-.5)*1.05);gestureLabel.textContent='TWO HANDS / ROTATE';
  }else{
    const hand=detected[0],pose=classifyHandPose(hand),pointer=getPalmPointer(hand);robotControl?.freezeOrbit();let scaleCommand=null;
    if(pose.mode==='open'&&!pose.fistCandidate){scaleCommand=singleHandScale(hand);robotControl?.setZoom(scaleCommand)}else robotControl?.freezeZoom();
    const interaction=robotControl?.updateHand(pointer,handDepthSignal(hand),pose.mode==='fist',pose.justFisted,performance.now());
    updateHandCursor(pointer,interaction,pose.mode);drawTcpOverlay(context,interaction,pointer);
    gestureLabel.textContent=interaction?.selected?'FIST / DRAGGING':pose.mode==='fist'?'FIST / NOT SELECTED':interaction?.near?'OPEN / CLOSE FIST':`OPEN / AIM · ${Math.round((scaleCommand||1)*100)}%`;
  }
}

async function cameraLoop(){if(!stream||!hands)return;if(!processing&&video.readyState>=2){processing=true;try{await hands.send({image:video})}finally{processing=false}}requestAnimationFrame(cameraLoop)}
async function startCamera(){
  const button=$('#cameraButton');button.textContent='REQUESTING CAMERA…';document.documentElement.requestFullscreen?.().catch(()=>{});
  try{
    stream=await navigator.mediaDevices.getUserMedia({video:{facingMode:'user',width:{ideal:1920},height:{ideal:1080}},audio:false});video.srcObject=stream;await video.play();document.body.classList.add('camera-live');$('#startPanel').classList.add('hidden');trackingLabel.textContent='SEARCHING';trackingDot.classList.add('live');
    hands=new Hands({locateFile:file=>`https://cdn.jsdelivr.net/npm/@mediapipe/hands/${file}`});hands.setOptions({maxNumHands:2,modelComplexity:1,minDetectionConfidence:.65,minTrackingConfidence:.62});hands.onResults(drawTracking);cameraLoop();
  }catch(error){button.innerHTML='<i>◎</i> TRY CAMERA AGAIN';trackingLabel.textContent='CAMERA BLOCKED';console.error(error)}
}

$('#cameraButton').addEventListener('click',startCamera);
$('#fullscreenButton').addEventListener('click',()=>document.fullscreenElement?document.exitFullscreen?.():document.documentElement.requestFullscreen?.());
initRobot();
