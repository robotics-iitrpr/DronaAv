/** @type {import('tailwindcss').Config} */
export default {
  content: ['./index.html', './src/**/*.{ts,tsx}'],
  theme: {
    extend: {
      colors: {
        studio: {
          canvas: '#F0F7FF',
          wash: '#E8F3FF',
          card: '#FFFFFF',
          chip: '#F1F6FC',
          border: '#D6E6F7',
          grid: '#CBDCEB',
          navy: '#0F172A',
          slate: '#475569',
          electric: '#0284C7',
          royal: '#2563EB',
          emerald: '#059669',
          amber: '#D97706',
          coral: '#E11D48',
        },
      },
      fontFamily: {
        sans: [
          'Inter',
          'ui-sans-serif',
          'system-ui',
          '-apple-system',
          'BlinkMacSystemFont',
          'Segoe UI',
          'Roboto',
          'sans-serif',
        ],
        mono: [
          'JetBrains Mono',
          'ui-monospace',
          'SFMono-Regular',
          'Menlo',
          'Monaco',
          'Consolas',
          'monospace',
        ],
      },
      boxShadow: {
        studio: '0 2px 10px rgba(15, 23, 42, 0.05)',
        studioHover: '0 6px 18px rgba(15, 23, 42, 0.08)',
      },
    },
  },
  plugins: [],
};
