import trimesh
import pathlib
import shutil
import xml.etree.ElementTree as ET

def get_image_filenames_from_dae(dae_path):
    """DAE 파일에서 이미지 파일명들을 추출"""
    image_files = []

    try:
        tree = ET.parse(dae_path)
        root = tree.getroot()

        # COLLADA 네임스페이스 처리
        ns = {'collada': 'http://www.collada.org/2005/11/COLLADASchema'}

        # 이미지 요소 찾기
        images = root.findall(".//collada:image", ns)
        for img in images:
            init_from = img.find("collada:init_from", ns)
            if init_from is not None:
                image_path = init_from.text
                filename = pathlib.Path(image_path).name
                image_files.append(filename)

    except Exception as e:
        print(f"이미지 추출 오류: {e}")

    return image_files

def convert_dae_to_obj_with_textures(dae_path, out_dir):
    dae_path = pathlib.Path(dae_path)
    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    try:
        # 1. DAE 파일을 trimesh로 로드
        scene = trimesh.load(dae_path, force='scene')

        if not scene.geometry:
            print(f"⚠️ WARNING: {dae_path.name}에서 geometry를 찾을 수 없습니다.")
            return False

        # 2. OBJ 파일 내보내기
        obj_path = out_dir / (dae_path.stem.replace("_visual", "") + ".obj")

        # trimesh.export()를 사용하여 OBJ와 MTL 함께 내보내기
        # 방법 1: 전체 scene 내보내기
        export_result = scene.export(file_type="obj")

        # export 결과가 bytes인 경우 텍스트로 변환
        if isinstance(export_result, bytes):
            export_result = export_result.decode('utf-8')

        obj_path.write_text(export_result)

        # 3. MTL 파일 별도 생성 (trimesh가 자동 생성하지 않는 경우)
        mtl_path = out_dir / (obj_path.stem + ".mtl")

        # 4. 텍스처 추출 및 MTL 생성
        mtl_content = []
        texture_files = []

        # 방법 1: trimesh에서 텍스처 추출
        for geometry_name, geometry in scene.geometry.items():
            if hasattr(geometry, 'visual') and hasattr(geometry.visual, 'material'):
                material = geometry.visual.material
                material_name = f"material_{geometry_name}"

                # MTL 내용 생성
                mtl_content.append(f"newmtl {material_name}")

                # baseColorTexture가 있는 경우
                if hasattr(material, 'baseColorTexture') and material.baseColorTexture is not None:
                    texture_filename = f"{obj_path.stem}_texture_{len(texture_files)}.png"
                    texture_path = out_dir / texture_filename

                    # PIL 이미지를 파일로 저장
                    material.baseColorTexture.save(texture_path)
                    texture_files.append(texture_filename)

                    mtl_content.append(f"map_Kd {texture_filename}")

                # 기본 material 속성들
                mtl_content.append("Ka 1.000 1.000 1.000")  # ambient
                mtl_content.append("Kd 1.000 1.000 1.000")  # diffuse
                mtl_content.append("Ks 0.000 0.000 0.000")  # specular
                mtl_content.append("Ns 10.000")             # specular exponent
                mtl_content.append("")

        # 5. 방법 2: DAE XML에서 직접 이미지 파일명 추출
        dae_image_files = get_image_filenames_from_dae(dae_path)

        # DAE와 같은 디렉토리에서 텍스처 파일들을 찾아서 복사
        materials_dir = dae_path.parent.parent / "materials" / "textures"
        if materials_dir.exists():
            for image_file in dae_image_files:
                src_path = materials_dir / image_file
                if src_path.exists():
                    dst_path = out_dir / image_file
                    shutil.copy2(src_path, dst_path)
                    texture_files.append(image_file)
                    print(f"  텍스처 복사됨: {image_file}")

        # 6. MTL 파일 저장
        if mtl_content:
            mtl_path.write_text('\n'.join(mtl_content))
            print(f"✅ MTL 저장됨: {mtl_path}")
        else:
            # 기본 MTL 생성
            default_mtl = [
                f"newmtl {obj_path.stem}",
                "Ka 1.000 1.000 1.000",
                "Kd 0.800 0.800 0.800",
                "Ks 0.000 0.000 0.000",
                "Ns 10.000"
            ]
            mtl_path.write_text('\n'.join(default_mtl))
            print(f"✅ 기본 MTL 생성됨: {mtl_path}")

        print(f"✅ OBJ 저장됨: {obj_path}")
        print(f"📁 텍스처 파일들: {texture_files}")

        return True

    except Exception as e:
        print(f"❌ 오류 발생: {e}")
        return False

def visualize_obj_with_textures(obj_path, mtl_path=None):
    """OBJ 파일과 텍스처를 3D로 시각화"""
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D
    import numpy as np

    try:
        # OBJ 파일을 trimesh로 로드
        mesh = trimesh.load(obj_path)

        print(f"📊 메시 정보:")
        print(f"  - 버텍스 개수: {len(mesh.vertices)}")
        print(f"  - 면 개수: {len(mesh.faces)}")
        print(f"  - 바운딩 박스: {mesh.bounds}")

        # 3D 플롯 생성
        fig = plt.figure(figsize=(15, 5))

        # 서브플롯 1: 와이어프레임
        ax1 = fig.add_subplot(131, projection='3d')
        vertices = mesh.vertices
        faces = mesh.faces

        # 와이어프레임 그리기
        for face in faces[:min(1000, len(faces))]:  # 너무 많으면 1000개만
            triangle = vertices[face]
            triangle = np.vstack([triangle, triangle[0]])  # 삼각형 닫기
            ax1.plot(triangle[:, 0], triangle[:, 1], triangle[:, 2], 'b-', alpha=0.3, linewidth=0.5)

        ax1.set_title('Wireframe View')
        ax1.set_xlabel('X')
        ax1.set_ylabel('Y')
        ax1.set_zlabel('Z')

        # 서브플롯 2: 포인트 클라우드
        ax2 = fig.add_subplot(132, projection='3d')
        ax2.scatter(vertices[::10, 0], vertices[::10, 1], vertices[::10, 2],
                   c=vertices[::10, 2], cmap='viridis', s=1, alpha=0.6)
        ax2.set_title('Point Cloud (Z-colored)')
        ax2.set_xlabel('X')
        ax2.set_ylabel('Y')
        ax2.set_zlabel('Z')

        # 서브플롯 3: 텍스처 정보
        ax3 = fig.add_subplot(133)

        # 텍스처 이미지가 있으면 표시
        texture_shown = False
        obj_dir = pathlib.Path(obj_path).parent

        # 같은 디렉토리에서 텍스처 파일 찾기
        for ext in ['.png', '.jpg', '.jpeg']:
            texture_files = list(obj_dir.glob(f"*{ext}"))
            if texture_files:
                # 첫 번째 텍스처 파일 표시
                texture_path = texture_files[0]
                try:
                    from PIL import Image
                    img = Image.open(texture_path)
                    ax3.imshow(img)
                    ax3.set_title(f'Texture: {texture_path.name}')
                    ax3.axis('off')
                    texture_shown = True
                    print(f"🎨 텍스처 로드됨: {texture_path.name}")
                    break
                except Exception as e:
                    print(f"텍스처 로드 실패: {e}")

        if not texture_shown:
            ax3.text(0.5, 0.5, 'No Texture Found', ha='center', va='center',
                    transform=ax3.transAxes, fontsize=12)
            ax3.set_title('Texture')
            ax3.axis('off')

        plt.tight_layout()
        plt.show()

        # 추가: trimesh의 내장 시각화 (별도 창)
        try:
            print("🎮 Interactive 3D 뷰어 실행 중...")
            print("  (창이 열리지 않으면 pyglet이 설치되지 않았을 수 있습니다)")
            mesh.show()
        except Exception as e:
            print(f"Interactive 뷰어 실행 실패: {e}")
            print("  해결책: pip install pyglet")

        return True

    except Exception as e:
        print(f"❌ 시각화 오류: {e}")
        return False

def main():
    # dae_path = "/Users/greatkr/CloudStation/97.datahub/robot-models/husky/models/a300/chassis.dae"
    # out_dir = "/Users/greatkr/CloudStation/97.datahub/robot-models/Husky-A300/meshes/a300/output"
    dae_path = "/Users/greatkr/dev-sdx/aws-robomaker/aws-robomaker-small-house-world/models/aws_robomaker_residential_SofaC_01/meshes/aws_SofaC_01_collision.DAE"
    out_dir = "/Users/greatkr/CloudStation/97.datahub/robot-models/husky/models/aws_robomaker_residential_SofaC_01/meshes/convex_output"

    print("=== DAE를 OBJ로 변환 ===")
    success = convert_dae_to_obj_with_textures(dae_path, out_dir)

    if success:
        print("\n=== 완료!!! ===")
    else:
        print("❌ 변환 실패로 시각화를 건너뜁니다.")

if __name__ == "__main__":
    main()