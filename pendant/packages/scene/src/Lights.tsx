// 빛 (0048의 5): 흰 PLA와 검은 PLA가 다 읽히게 위에서 고르게 비춘다. 그림자는 그리지 않는다 (폰에서 가볍게).

export function Lights() {
  return (
    <group name="lights">
      <hemisphereLight args={["#ffffff", "#5b6470", 1.6]} position={[0, 0, 1]} />
      <directionalLight args={["#ffffff", 1.9]} position={[700, -450, 1100]} />
      <directionalLight args={["#ffffff", 0.7]} position={[-600, 500, 400]} />
    </group>
  );
}
