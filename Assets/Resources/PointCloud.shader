// Vertex-colored point cloud for URP. Each point is four vertices at the same
// position; the UV says which corner of a camera-facing square it becomes.
Shader "JetArm/PointCloud"
{
    Properties
    {
        _PointSize ("Point Size (m)", Float) = 0.008
        _Tint ("Tint", Color) = (1, 1, 1, 1)
    }
    SubShader
    {
        Tags { "RenderPipeline" = "UniversalPipeline" "RenderType" = "Opaque" "Queue" = "Geometry" }
        Pass
        {
            Tags { "LightMode" = "UniversalForward" }
            Cull Off
            ZWrite On

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag
            #include "Packages/com.unity.render-pipelines.core/ShaderLibrary/Color.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            CBUFFER_START(UnityPerMaterial)
                float _PointSize;
                float4 _Tint;
            CBUFFER_END

            struct Attributes
            {
                float3 positionOS : POSITION;
                float4 color : COLOR;
                float2 corner : TEXCOORD0;
            };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                half4 color : COLOR;
            };

            float3 Decode(float3 color)
            {
                #ifdef UNITY_COLORSPACE_GAMMA
                    return color;
                #else
                    return SRGBToLinear(color);
                #endif
            }

            Varyings Vert(Attributes input)
            {
                Varyings output;
                float3 positionVS = TransformWorldToView(TransformObjectToWorld(input.positionOS));
                positionVS.xy += input.corner * _PointSize * 0.5;
                output.positionCS = TransformWViewToHClip(positionVS);
                output.color = half4(Decode(input.color.rgb) * _Tint.rgb, 1);
                return output;
            }

            half4 Frag(Varyings input) : SV_Target
            {
                return input.color;
            }
            ENDHLSL
        }
    }
}
