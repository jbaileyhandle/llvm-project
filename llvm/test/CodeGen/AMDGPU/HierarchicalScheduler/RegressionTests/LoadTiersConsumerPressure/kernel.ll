declare i32 @llvm.amdgcn.workitem.id.x()

define amdgpu_kernel void @loads_6_sum(ptr addrspace(1) noalias %in, ptr addrspace(1) noalias %out) {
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
  %p4 = getelementptr i32, ptr addrspace(1) %src, i32 128
  %v4 = load i32, ptr addrspace(1) %p4, align 4
  %p5 = getelementptr i32, ptr addrspace(1) %src, i32 160
  %v5 = load i32, ptr addrspace(1) %p5, align 4

  %r1 = add i32 %v0, %v1
  %r2 = add i32 %r1, %v2
  %r3 = add i32 %r2, %v3
  %r4 = add i32 %r3, %v4
  %r5 = add i32 %r4, %v5
  store i32 %r5, ptr addrspace(1) %dst, align 4
  ret void
}
