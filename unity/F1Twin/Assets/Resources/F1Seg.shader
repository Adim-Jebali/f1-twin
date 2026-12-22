// Shader de remplacement pour la caméra de segmentation : couleur de classe unie, sans éclairage ni brume.
Shader "Hidden/F1Seg"
{
    Properties { _SegColor ("Classe", Color) = (0,0,0,1) }
    SubShader
    {
        Tags { "RenderType"="Opaque" }
        Pass
        {
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #include "UnityCG.cginc"
            fixed4 _SegColor;
            float4 vert(float4 p : POSITION) : SV_POSITION { return UnityObjectToClipPos(p); }
            fixed4 frag() : SV_Target { return _SegColor; }
            ENDCG
        }
    }
}
