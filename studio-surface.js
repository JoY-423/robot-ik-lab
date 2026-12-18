/* WebGL point samples from the displayed robot. The sampler keeps its local
 * coordinates when a joint turns, so points never crawl over the surface. */
const StudioSurface = (() => {
  const cache = new WeakMap();
  const vector = () => new THREE.Vector3();
  const light = vector().set(.32,-.38,.87).normalize();

  function source(geometry) {
    if (cache.has(geometry)) return cache.get(geometry);
    const pos = geometry.attributes.position;
    const index = geometry.index.array;
    const cdf = new Float64Array(index.length/3);
    const a=vector(), b=vector(), c=vector();
    let area=0;
    for (let i=0; i<index.length; i+=3) {
      a.fromBufferAttribute(pos,index[i]);
      b.fromBufferAttribute(pos,index[i+1]).sub(a);
      c.fromBufferAttribute(pos,index[i+2]).sub(a);
      area+=b.cross(c).length()*.5;
      cdf[i/3]=area;
    }
    const points=[], normals=[];
    function fill(count) {
      while (points.length<count) {
        // A low-discrepancy sequence gives repeatable triangle and barycentric
        // coordinates. Longer parts simply consume a longer prefix.
        const n=points.length+1;
        const target=(n*.61803398875%1)*area;
        let lo=0, hi=cdf.length-1;
        while (lo<hi) {
          const mid=(lo+hi)>>1;
          if (cdf[mid]<=target) lo=mid+1;
          else hi=mid;
        }
        const i=lo*3;
        a.fromBufferAttribute(pos,index[i]);
        b.fromBufferAttribute(pos,index[i+1]).sub(a);
        c.fromBufferAttribute(pos,index[i+2]).sub(a);
        const u=Math.sqrt(n*.75487766625%1), v=n*.56984029099%1;
        points.push(a.clone().addScaledVector(b,u*(1-v)).addScaledVector(c,u*v));
        normals.push(b.cross(c).normalize().clone());
      }
    }
    let lines;
    function edges() {
      if (!lines) {
        const wire=new THREE.EdgesGeometry(geometry,6);
        lines=wire.attributes.position;
        wire.dispose();
      }
      return lines;
    }
    const data = {area, points, normals, fill, edges, pos, index};
    cache.set(geometry, data);
    return data;
  }

  function slice(pieces,{axis,value}) {
    const lines=[];
    for (const piece of pieces) {
      const pts=piece.world, idx=piece.data.index;
      for (let t=0; t<idx.length; t+=3) {
        const a=idx[t]*3, b=idx[t+1]*3, c=idx[t+2]*3;
        const u=pts[a+axis]-value, v=pts[b+axis]-value, w=pts[c+axis]-value;
        if (Math.min(u,v,w)>0 || Math.max(u,v,w)<0 || (!u&&!v&&!w)) continue;
        const hits=[];
        function edge(i,j,p,q) {
          if (p===0) hits.push([pts[i],pts[i+1],pts[i+2]]);
          if (p*q>=0) return;
          const f=p/(p-q);
          hits.push([0,1,2].map(k=>pts[i+k]+f*(pts[j+k]-pts[i+k])));
        }
        edge(a,b,u,v);
        edge(b,c,v,w);
        edge(c,a,w,u);
        if (hits.length===2) lines.push(hits);
      }
    }
    return lines;
  }

  function outline(pieces) {
    const lines=[], a=vector(), b=vector();
    for (const {data, transform} of pieces) {
      const edges=data.edges();
      for (let i=0; i<edges.count; i+=2) {
        a.fromBufferAttribute(edges,i).applyMatrix4(transform);
        b.fromBufferAttribute(edges,i+1).applyMatrix4(transform);
        if (a.distanceToSquared(b)>1.6) lines.push([a.toArray(),b.toArray()]);
      }
    }
    return lines;
  }

  function sample(root) {
    const groups=new Map();
    let weight=0;
    root.updateMatrixWorld(true);
    root.traverse(mesh=>{
      const id=mesh.userData.particleId;
      if (!mesh.isMesh || !id || !mesh.geometry.index) return;
      const data=source(mesh.geometry);
      const {x,y,z}=mesh.scale;
      const size=Math.pow(data.area*(x*y+y*z+z*x)/3,.8);
      if (!(size>0)) return;
      weight+=size;
      if (!groups.has(id)) groups.set(id,[]);
      groups.get(id).push({data, transform:mesh.matrixWorld.clone(),size});
    });
    const parts=new Map(), p=vector(), normal=vector();
    for (const [id,pieces] of groups) {
      const points=[], shading=[];
      const bounds=new THREE.Box3();
      for (const piece of pieces) {
        const {data,transform,size}=piece;
        const count=Math.ceil(24000*size/weight);
        data.fill(count);
        const nm=new THREE.Matrix3().getNormalMatrix(transform);
        for (let i=0; i<count; i++) {
          points.push(p.copy(data.points[i]).applyMatrix4(transform).toArray());
          normal.copy(data.normals[i]).applyMatrix3(nm).normalize();
          shading.push(.52+.48*Math.max(0,normal.dot(light)));
        }
        // Use the actual vertices for slider limits, not the corners of a
        // rotated bounding box. Keep them for repeated cuts at this pose.
        const vertices=data.pos.clone().applyMatrix4(transform);
        bounds.union(new THREE.Box3().setFromBufferAttribute(vertices));
        piece.world=vertices.array;
      }
      let wires;
      parts.set(id,{points,shading,extents:[bounds.min.toArray(),bounds.max.toArray()],
        get wires(){return wires ??= outline(pieces);},
        section:cut=>slice(pieces,cut)});
    }
    return parts;
  }
  return {sample};
})();
