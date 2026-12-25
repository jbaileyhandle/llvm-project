declare i32 @llvm.amdgcn.workitem.id.x()

define amdgpu_kernel void @indexstores_4(ptr addrspace(1) noalias %in, ptr addrspace(1) noalias %out) {
  %tid = call i32 @llvm.amdgcn.workitem.id.x()
  %src = getelementptr i32, ptr addrspace(1) %in, i32 %tid
  %dst = getelementptr i32, ptr addrspace(1) %out, i32 %tid

  %p0 = getelementptr i32, ptr addrspace(1) %src, i32 0
  %v0 = load i32, ptr addrspace(1) %p0, align 4
  %p1 = getelementptr i32, ptr addrspace(1) %src, i32 32
  %v1 = load i32, ptr addrspace(1) %p1, align 4
  %p2 = getelementptr i32, ptr addrspace(1) %src, i32 64
  %v2 = load i32, ptr addrspace(1) %p2, align 4
  %p3 = getelementptr i32, ptr addrspace(1) %src, i32 96
  %v3 = load i32, ptr addrspace(1) %p3, align 4

  %key = and i32 %v0, 255
  %slot = getelementptr i32, ptr addrspace(1) %src, i32 %key
  %dep = load i32, ptr addrspace(1) %slot, align 4

  %q1 = getelementptr i32, ptr addrspace(1) %dst, i32 32
  store i32 %v1, ptr addrspace(1) %q1, align 4
  %q2 = getelementptr i32, ptr addrspace(1) %dst, i32 64
  store i32 %v2, ptr addrspace(1) %q2, align 4
  %q3 = getelementptr i32, ptr addrspace(1) %dst, i32 96
  store i32 %v3, ptr addrspace(1) %q3, align 4
  store i32 %dep, ptr addrspace(1) %dst, align 4
  ret void
}
